"""Pure-CPU NVIDIA Omniverse NuRec (.usdz / .nurec) utilities and 6-DoF alignment solver (M009).

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, `carb`, or `msgpack` imports so pure-CPU
tests and offline tooling execute cleanly without Isaac Sim or extra venv dependencies.
"""

from __future__ import annotations

import gzip
import io
import json
import math
import os
import struct
import sys
import zipfile
from dataclasses import asdict, dataclass
from typing import Any, Callable, Sequence

import numpy as np

SH_C0: float = 0.28209479177387814
_USDZ_ALIGNMENT: int = 64
_USDZ_PADDING_EXTRA_ID: int = 0x1986
_NUREC_VERSION: str = "0.2.576"
DEFAULT_NUREC_TRACK_RELPATH: str = os.path.join("openStreetUSD", "arcpro_track_nurec_3dgs.usdz")

_PLY_DTYPES: dict[str, str] = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2", "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4", "double": "f8", "float64": "f8",
}


def rgb_to_sh_dc(rgb: np.ndarray) -> np.ndarray:
    """Convert linear/sRGB [0, 1] colors (N, 3) to 3DGS degree-0 SH DC coefficients."""
    return ((np.asarray(rgb, dtype=np.float32) - 0.5) / SH_C0).astype(np.float32)


def sh_dc_to_rgb(sh_dc: np.ndarray) -> np.ndarray:
    """Convert 3DGS degree-0 SH DC coefficients (N, 3) back to clipped [0, 1] RGB."""
    return np.clip(np.asarray(sh_dc, dtype=np.float32) * SH_C0 + 0.5, 0.0, 1.0).astype(np.float32)


def rotmat_to_quat_wxyz(rot: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a proper 3x3 rotation matrix to a unit WXYZ quaternion (Shepperd's method)."""
    m = np.asarray(rot, dtype=np.float64)
    tr = float(m[0, 0] + m[1, 1] + m[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = np.array([0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s])
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(max(1.0 + m[0, 0] - m[1, 1] - m[2, 2], 1e-12)) * 2.0
        q = np.array([(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s])
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(max(1.0 + m[1, 1] - m[0, 0] - m[2, 2], 1e-12)) * 2.0
        q = np.array([(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s])
    else:
        s = math.sqrt(max(1.0 + m[2, 2] - m[0, 0] - m[1, 1], 1e-12)) * 2.0
        q = np.array([(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s])
    q /= max(float(np.linalg.norm(q)), 1e-12)
    if q[0] < 0.0:
        q = -q
    return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))


@dataclass
class NuRecAlignment:
    """Metric 6-DoF/7-DoF alignment mapping a NuRec .usdz into ARCPro USD world space."""

    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rot_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    rmse_m: float = 0.0
    landmarks: tuple[str, ...] = ()
    source_path: str = ""

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        for k in ("pos", "rot_wxyz", "scale", "landmarks"):
            d[k] = list(d[k])
        return d

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> NuRecAlignment:
        pos = tuple(float(v) for v in data.get("pos", (0.0, 0.0, 0.0)))
        rot = tuple(float(v) for v in data.get("rot_wxyz", (1.0, 0.0, 0.0, 0.0)))
        raw_s = data.get("scale", (1.0, 1.0, 1.0))
        scale = (float(raw_s),) * 3 if isinstance(raw_s, (int, float)) else tuple(float(v) for v in raw_s)
        if len(pos) != 3 or len(rot) != 4 or len(scale) != 3:
            raise ValueError(f"Invalid NuRecAlignment lengths: pos={len(pos)}, rot={len(rot)}, scale={len(scale)}")
        return cls(
            pos=pos, rot_wxyz=rot, scale=scale, rmse_m=float(data.get("rmse_m", 0.0)),
            landmarks=tuple(str(x) for x in data.get("landmarks", ())), source_path=str(data.get("source_path", "")),
        )


def save_alignment(alignment: NuRecAlignment, path: str) -> str:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fp:
        json.dump(alignment.to_dict(), fp, indent=2)
    return path


def load_alignment(path: str) -> NuRecAlignment:
    with open(path, encoding="utf-8") as fp:
        return NuRecAlignment.from_dict(json.load(fp))


def resolve_alignment_from_path(align_json: str | None) -> NuRecAlignment | None:
    p = (align_json or "").strip()
    return load_alignment(p) if p else None


def fit_rigid_alignment_3d(
    src_pts: np.ndarray,
    dst_pts: np.ndarray,
    *,
    allow_scale: bool = True,
    landmarks: Sequence[str] = (),
    source_path: str = "",
) -> NuRecAlignment:
    """Solve Umeyama (1991) rigid/similarity transform `dst ≈ R @ (s * src) + t`."""
    src = np.asarray(src_pts, dtype=np.float64)
    dst = np.asarray(dst_pts, dtype=np.float64)
    if src.ndim != 2 or dst.ndim != 2 or src.shape != dst.shape or src.shape[1] != 3 or src.shape[0] < 3:
        raise ValueError(f"Expected >=3 matched 3D points, got src={src.shape}, dst={dst.shape}")
    mu_s, mu_d = src.mean(axis=0), dst.mean(axis=0)
    xc, yc = src - mu_s, dst - mu_d
    var_s = float(np.mean(np.sum(xc * xc, axis=1)))
    if var_s < 1e-12:
        raise ValueError("Degenerate source landmarks (zero spatial variance).")
    cov = (yc.T @ xc) / float(src.shape[0])
    u, svals, vt = np.linalg.svd(cov)
    d_sign = np.ones(3, dtype=np.float64)
    if np.linalg.det(u) * np.linalg.det(vt) < 0.0:
        d_sign[2] = -1.0
    rot = u @ np.diag(d_sign) @ vt
    scale = float(np.sum(svals * d_sign) / var_s) if allow_scale else 1.0
    t = mu_d - scale * (rot @ mu_s)
    pred = (scale * (src @ rot.T)) + t
    rmse = float(np.sqrt(np.mean(np.sum((pred - dst) ** 2, axis=1))))
    return NuRecAlignment(
        pos=(float(t[0]), float(t[1]), float(t[2])), rot_wxyz=rotmat_to_quat_wxyz(rot),
        scale=(scale, scale, scale), rmse_m=rmse, landmarks=tuple(str(x) for x in landmarks), source_path=source_path,
    )


def build_3dgut_nurec_template(
    positions: np.ndarray,
    rotations: np.ndarray,
    scales: np.ndarray,
    densities: np.ndarray,
    features_albedo: np.ndarray,
    features_specular: np.ndarray | None = None,
    *,
    n_active_features: int = 0,
    radiance_sph_degree: int = 3,
    density_activation: str = "sigmoid",
    scale_activation: str = "exp",
) -> dict[str, Any]:
    """Build official NVIDIA 3DGRUT NuRec v0.2.576 `nre_data` state dict."""
    pos = np.asarray(positions, dtype=np.float16).reshape(-1, 3)
    n = pos.shape[0]
    rot = np.asarray(rotations, dtype=np.float16).reshape(n, 4)
    scl = np.asarray(scales, dtype=np.float16).reshape(n, 3)
    den = np.asarray(densities, dtype=np.float16).reshape(n, 1)
    alb = np.asarray(features_albedo, dtype=np.float16).reshape(n, 3)
    spec_cols = 3 * ((radiance_sph_degree + 1) ** 2 - 1)
    spec = np.zeros((n, spec_cols), dtype=np.float16) if features_specular is None else np.asarray(features_specular, dtype=np.float16).reshape(n, -1)
    extra = np.zeros((n, 0), dtype=np.float16)
    n_act = np.array([int(n_active_features)], dtype=np.int64)
    prefix = ".gaussians_nodes.gaussians."
    sd: dict[str, Any] = {"._extra_state": {"obj_track_ids": {"gaussians": []}}}
    for key, arr in (("positions", pos), ("rotations", rot), ("scales", scl), ("densities", den),
                     ("extra_signal", extra), ("features_albedo", alb), ("features_specular", spec)):
        sd[prefix + key] = arr.tobytes()
        sd[prefix + key + ".shape"] = list(arr.shape)
    sd[prefix + "n_active_features"] = n_act.tobytes()
    sd[prefix + "n_active_features.shape"] = []
    return {
        "nre_data": {
            "version": _NUREC_VERSION, "model": "nre",
            "config": {
                "layers": {"gaussians": {
                    "name": "sh-gaussians", "device": "cuda", "density_activation": density_activation,
                    "scale_activation": scale_activation, "rotation_activation": "normalize", "precision": 16,
                    "particle": {
                        "density_kernel_planar": False, "density_kernel_degree": 2,
                        "density_kernel_density_clamping": False, "density_kernel_min_response": 0.0113,
                        "radiance_sph_degree": int(radiance_sph_degree),
                    },
                    "transmittance_threshold": 0.001,
                }},
                "renderer": {
                    "name": "3dgut-nrend", "log_level": 3, "force_update": False,
                    "update_step_train_batch_end": False, "per_ray_features": False, "global_z_order": False,
                    "projection": {
                        "n_rolling_shutter_iterations": 5, "ut_dim": 3, "ut_alpha": 1.0, "ut_beta": 2.0,
                        "ut_kappa": 0.0, "ut_require_all_sigma_points": False, "image_margin_factor": 0.1,
                        "min_projected_ray_radius": 0.5477225575051661,
                    },
                    "culling": {"rect_bounding": True, "tight_opacity_bounding": True, "tile_based": True,
                                "near_clip_distance": 1e-8, "far_clip_distance": 3.402823466e38},
                    "render": {"mode": "kbuffer", "k_buffer_size": 0},
                },
                "name": "gaussians_primitive",
                "appearance_embedding": {"name": "skip-appearance", "embedding_dim": 0, "device": "cuda"},
                "background": {"name": "skip-background", "device": "cuda", "composite_in_linear_space": False},
            },
            "state_dict": sd,
        }
    }


def _render_settings_usda_block() -> str:
    return (
        '    customLayerData = {\n        dictionary renderSettings = {\n'
        '            int "rtx:directLighting:sampledLighting:samplesPerPixel" = 8\n'
        '            bool "rtx:material:enableRefraction" = 0\n'
        '            bool "rtx:matteObject:visibility:secondaryRays" = 1\n'
        '            bool "rtx:post:histogram:enabled" = 0\n'
        '            bool "rtx:post:registeredCompositing:invertColorCorrection" = 1\n'
        '            bool "rtx:post:registeredCompositing:invertToneMap" = 1\n'
        '            int "rtx:post:tonemap:op" = 2\n'
        '            bool "rtx:raytracing:fractionalCutoutOpacity" = 0\n'
        '            string "rtx:rendermode" = "RaytracedLighting"\n        }\n    }\n'
    )


def format_gauss_usda(positions: np.ndarray, nurec_filename: str = "gauss.nurec") -> str:
    """Format pure-ASCII `gauss.usda` defining `/World/gauss` `UsdVol.Volume` + `OmniNuRecFieldAsset`s."""
    pos = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
    lo, hi = pos.min(axis=0), pos.max(axis=0)
    lo_s = f"({lo[0]:.6f}, {lo[1]:.6f}, {lo[2]:.6f})"
    hi_s = f"({hi[0]:.6f}, {hi[1]:.6f}, {hi[2]:.6f})"
    rel_f = f"@./{nurec_filename}@"
    return (
        f'#usda 1.0\n(\n{_render_settings_usda_block()}    defaultPrim = "World"\n'
        '    metersPerUnit = 1\n    timeCodesPerSecond = 24\n    upAxis = "Z"\n)\n\n'
        'def Xform "World"\n{\n    def Volume "gauss"\n    {\n'
        f'        float3[] extent = [{lo_s}, {hi_s}]\n'
        '        rel field:density = </World/gauss/density_field>\n'
        '        rel field:emissiveColor = </World/gauss/emissive_color_field>\n'
        f'        custom float3 omni:nurec:crop:maxBounds = {hi_s}\n'
        f'        custom float3 omni:nurec:crop:minBounds = {lo_s}\n'
        '        custom bool omni:nurec:isNuRecVolume = 1\n'
        '        custom float3 omni:nurec:offset = (0, 0, 0)\n'
        '        custom bool omni:nurec:useProxyTransform = 0\n'
        '        custom rel proxy\n'
        '        matrix4d xformOp:transform = ( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1) )\n'
        '        uniform token[] xformOpOrder = ["xformOp:transform"]\n\n'
        '        def OmniNuRecFieldAsset "density_field"\n        {\n'
        '            custom token fieldDataType = "float"\n            custom token fieldName = "density"\n'
        f'            custom token fieldRole = "density"\n            custom asset filePath = {rel_f}\n        }}\n\n'
        '        def OmniNuRecFieldAsset "emissive_color_field"\n        {\n'
        '            custom token fieldDataType = "float3"\n            custom token fieldName = "emissiveColor"\n'
        f'            custom token fieldRole = "emissiveColor"\n            custom asset filePath = {rel_f}\n'
        '            custom float4 omni:nurec:ccmB = (0, 0, 1, 0)\n'
        '            custom float4 omni:nurec:ccmG = (0, 1, 0, 0)\n'
        '            custom float4 omni:nurec:ccmR = (1, 0, 0, 0)\n        }\n    }\n}\n'
    )


def format_default_usda(gauss_filename: str = "gauss.usda") -> str:
    """Format pure-ASCII root `default.usda` referencing `@./gauss.usda@`."""
    return (
        f'#usda 1.0\n(\n{_render_settings_usda_block()}    defaultPrim = "World"\n'
        '    metersPerUnit = 1\n    timeCodesPerSecond = 24\n    upAxis = "Z"\n)\n\n'
        f'def Xform "World"\n{{\n    over "gauss" (\n        prepend references = @./{gauss_filename}@\n    )\n'
        '    {\n    }\n}\n'
    )


def _write_usdz_entry(zf: zipfile.ZipFile, filename: str, data: bytes | str) -> None:
    payload = data.encode("utf-8") if isinstance(data, str) else data
    offset = zf.fp.tell() + 30 + len(filename.encode("utf-8"))
    pad = (-offset) % _USDZ_ALIGNMENT
    if 0 < pad < 4:
        pad += _USDZ_ALIGNMENT
    zi = zipfile.ZipInfo(filename)
    zi.compress_type = zipfile.ZIP_STORED
    if pad:
        zi.extra = struct.pack("<HH", _USDZ_PADDING_EXTRA_ID, pad - 4) + (b"\0" * (pad - 4))
    zf.writestr(zi, payload)


def write_nurec_usdz(
    output_path: str,
    positions: np.ndarray,
    rotations: np.ndarray,
    scales: np.ndarray,
    densities: np.ndarray,
    features_albedo: np.ndarray,
    features_specular: np.ndarray | None = None,
    *,
    n_active_features: int = 0,
    radiance_sph_degree: int = 3,
    packer: Callable[[Any], bytes] | None = None,
) -> str:
    """Serialize Gaussian arrays into a 64-byte aligned NVIDIA NuRec `.usdz` archive."""
    if packer is None:
        try:
            import msgpack  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "msgpack is required to pack .nurec payloads (run via /home/arika/IsaacLab/_isaac_sim/python.sh)."
            ) from exc
        packer = msgpack.packb
    template = build_3dgut_nurec_template(
        positions, rotations, scales, densities, features_albedo, features_specular,
        n_active_features=n_active_features, radiance_sph_degree=radiance_sph_degree,
    )
    buf = io.BytesIO()
    with gzip.GzipFile(fileobj=buf, mode="wb", compresslevel=0) as gz:
        gz.write(packer(template))
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    with zipfile.ZipFile(output_path, "w", compression=zipfile.ZIP_STORED) as zf:
        _write_usdz_entry(zf, "default.usda", format_default_usda("gauss.usda"))
        _write_usdz_entry(zf, "gauss.nurec", buf.getvalue())
        _write_usdz_entry(zf, "gauss.usda", format_gauss_usda(positions, "gauss.nurec"))
    return output_path


def validate_nurec_usdz(usdz_path: str) -> dict[str, Any]:
    """Validate USDZ container alignment, entry ordering, NuRec USDA tokens, and gzip payload."""
    with open(usdz_path, "rb") as raw_fp, zipfile.ZipFile(raw_fp, "r") as zf:
        infos = zf.infolist()
        names = [i.filename for i in infos]
        if not names or names[0] != "default.usda":
            raise ValueError(f"USDZ must start with default.usda, got {names[:3]}")
        for i in infos:
            if i.compress_type != zipfile.ZIP_STORED:
                raise ValueError(f"USDZ entry '{i.filename}' must be ZIP_STORED")
            raw_fp.seek(i.header_offset + 26)
            fname_len, extra_len = struct.unpack("<HH", raw_fp.read(4))
            data_off = i.header_offset + 30 + fname_len + extra_len
            if data_off % _USDZ_ALIGNMENT != 0:
                raise ValueError(f"USDZ entry '{i.filename}' not 64-byte aligned (offset={data_off})")
        gauss_txt = zf.read("gauss.usda").decode("utf-8")
        for tok in ("OmniNuRecFieldAsset", "omni:nurec:isNuRecVolume", "field:density", "field:emissiveColor"):
            if tok not in gauss_txt:
                raise ValueError(f"gauss.usda missing required token '{tok}'")
        nurec_gz = zf.read("gauss.nurec")
        raw_nurec = gzip.decompress(nurec_gz)
    return {"valid": True, "entries": names, "nurec_bytes": len(raw_nurec), "usdz_bytes": os.path.getsize(usdz_path)}


def read_ply_gaussians(ply_path: str) -> dict[str, np.ndarray]:
    """Read standard binary little-endian or ASCII 3DGS `.ply` into pre-activation NumPy arrays."""
    fmt, n_verts, props, in_vertex = "", 0, [], False
    with open(ply_path, "rb") as fp:
        while True:
            line = fp.readline().decode("ascii").strip()
            if line.startswith("format "):
                fmt = line.split()[1]
            elif line.startswith("element vertex "):
                n_verts, in_vertex = int(line.split()[2]), True
            elif line.startswith("element "):
                in_vertex = False
            elif line.startswith("property ") and in_vertex:
                parts = line.split()
                if len(parts) >= 3 and parts[1] in _PLY_DTYPES:
                    props.append((parts[2], _PLY_DTYPES[parts[1]]))
            elif line == "end_header":
                break
        if fmt == "binary_little_endian":
            dtype = np.dtype([(name, "<" + dt) for name, dt in props])
            arr = np.frombuffer(fp.read(n_verts * dtype.itemsize), dtype=dtype, count=n_verts)
            cols = {name: np.asarray(arr[name], dtype=np.float32) for name, _ in props}
        elif fmt == "ascii":
            mat = np.loadtxt(fp, dtype=np.float32, max_rows=n_verts).reshape(n_verts, len(props))
            cols = {name: mat[:, idx] for idx, (name, _) in enumerate(props)}
        else:
            raise ValueError(f"Unsupported PLY format '{fmt}'")
    pos = np.stack([cols["x"], cols["y"], cols["z"]], axis=1)
    alb = np.stack([cols["f_dc_0"], cols["f_dc_1"], cols["f_dc_2"]], axis=1)
    den = cols["opacity"].reshape(n_verts, 1)
    scl = np.stack([cols[k] for k in sorted([p for p in cols if p.startswith("scale_")], key=lambda s: int(s.split("_")[-1]))], axis=1)
    rot = np.stack([cols[k] for k in sorted([p for p in cols if p.startswith("rot_")], key=lambda s: int(s.split("_")[-1]))], axis=1)
    rest_names = sorted([p for p in cols if p.startswith("f_rest_")], key=lambda s: int(s.split("_")[-1]))
    if rest_names:
        n_sh = len(rest_names) // 3
        spec = np.stack([cols[k] for k in rest_names], axis=1).reshape(n_verts, 3, n_sh).transpose(0, 2, 1).reshape(n_verts, len(rest_names))
    else:
        spec = np.zeros((n_verts, 45), dtype=np.float32)
    return {"positions": pos, "rotations": rot, "scales": scl, "densities": den, "features_albedo": alb, "features_specular": spec}


def configure_rtx_nurec_settings(carb_settings: Any = None) -> dict[str, Any]:
    """Apply pre-Hydra RTX settings required for clean Isaac Sim 5.1 NuRec volume rendering."""
    applied: dict[str, Any] = {
        "/rtx-transient/dlssg/enabled": False,
        "/rtx/post/histogram/enabled": False,
        "/rtx/post/registeredCompositing/invertToneMap": True,
        "/rtx/post/registeredCompositing/invertColorCorrection": True,
        "/rtx/raytracing/fractionalCutoutOpacity": False,
    }
    settings = carb_settings
    if settings is None:
        try:
            import carb.settings  # type: ignore[import-not-found]
            settings = carb.settings.get_settings()
        except Exception:
            return applied
    for k, v in applied.items():
        try:
            settings.set(k, v)
        except Exception:
            pass
    return applied


def add_nurec_cli_args(parser: Any) -> Any:
    """Attach optional `--track_backend`, `--track_visual_usd`, and `--nurec_align_json` flags."""
    parser.add_argument("--track_backend", "--track-backend", dest="track_backend", type=str, choices=["usd", "nurec"], default=None)
    parser.add_argument("--track_visual_usd", "--track-visual-usd", dest="track_visual_usd", type=str, default=None)
    parser.add_argument("--nurec_align_json", "--nurec-align-json", dest="nurec_align_json", type=str, default=None)
    return parser


def apply_nurec_cli_env(args_cli: Any, root_dir: str = "") -> bool:
    """Propagate optional NuRec CLI args to env vars and return True if NuRec mode is active."""
    backend = getattr(args_cli, "track_backend", None)
    visual_usd = getattr(args_cli, "track_visual_usd", None)
    align_json = getattr(args_cli, "nurec_align_json", None)
    if backend:
        os.environ["ARCPRO_TRACK_BACKEND"] = str(backend).strip().lower()
    if visual_usd:
        os.environ["ARCPRO_TRACK_VISUAL_USD"] = str(visual_usd).strip()
    elif os.environ.get("ARCPRO_TRACK_BACKEND", "").strip().lower() == "nurec" and not os.environ.get("ARCPRO_TRACK_VISUAL_USD", "").strip():
        cand = os.path.join(root_dir, DEFAULT_NUREC_TRACK_RELPATH) if root_dir else DEFAULT_NUREC_TRACK_RELPATH
        if os.path.isfile(cand):
            os.environ["ARCPRO_TRACK_VISUAL_USD"] = cand
    if align_json:
        os.environ["ARCPRO_NUREC_ALIGN_JSON"] = str(align_json).strip()
    return (
        os.environ.get("ARCPRO_TRACK_BACKEND", "usd").strip().lower() == "nurec"
        or bool(os.environ.get("ARCPRO_TRACK_VISUAL_USD", "").strip())
    )


sys.modules.setdefault("mdp.nurec_utils", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.nurec_utils", sys.modules[__name__])
