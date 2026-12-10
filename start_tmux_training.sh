#!/bin/bash
# If invoked from inside tmux session 'training', detach execution to prevent suicide
if [ -n "$TMUX" ] && [ "${RUNNING_DETACHED:-0}" != "1" ]; then
    CURRENT_SESSION=$(tmux display-message -p '#S' 2>/dev/null || true)
    if [ "$CURRENT_SESSION" = "training" ]; then
        RUNNING_DETACHED=1 env -u TMUX nohup bash "$0" "$@" > /tmp/start_tmux.log 2>&1 &
        exit 0
    fi
fi

# Parse CLI flags: --fresh, --resume <ckpt>, --warm_start <ckpt>, --reset_log_std <val>, --multi_branch/--stage1/--stage2, --allowed_tokens <csv>, --go_signal/--phase2, --phase3/--intersection_server, --enable_depth, --traffic_stage <0..3>, --marl, --num_agents <2|3>, --marl_stage <1|2|3>, --unarbitrated_prob <float>, --vision_mode {rgb,yuv}
FRESH_START=0
EXPLICIT_CKPT=""
WARM_START_CKPT=""
RESET_LOG_STD=""
VISION_MODE="rgb"
MULTI_BRANCH=0
ALLOWED_TOKENS="-1.0,0.0,1.0"
ENABLE_GO_SIGNAL="${ARCPRO_ENABLE_GO_SIGNAL:-0}"
INTERSECTION_SERVER="${ARCPRO_INTERSECTION_SERVER:-0}"
ENABLE_DEPTH="${ARCPRO_ENABLE_DEPTH:-0}"
TRAFFIC_STAGE="${ARCPRO_TRAFFIC_STAGE:-0}"
RESET_DEPTH_WEIGHTS=0
RESET_PASS_WEIGHTS=0
MARL_MODE="${ARCPRO_MARL_MODE:-0}"
MARL_NUM_AGENTS="${ARCPRO_MARL_NUM_AGENTS:-2}"
MARL_STAGE="${ARCPRO_MARL_STAGE:-1}"
MARL_UNARBITRATED_PROB="${ARCPRO_UNARBITRATED_PROB:-}"

while [ $# -gt 0 ]; do
    case "$1" in
        --fresh|--scratch|clean|--clean)
            FRESH_START=1
            shift
            ;;
        --multi_branch|--multi-branch|--stage2|--stage-2)
            MULTI_BRANCH=1
            ALLOWED_TOKENS="-1.0,0.0,1.0"
            shift
            ;;
        --stage1|--stage-1)
            MULTI_BRANCH=1
            ALLOWED_TOKENS="-1.0,0.0"
            shift
            ;;
        --allowed_tokens|--allowed-tokens)
            if [ -n "${2:-}" ]; then
                MULTI_BRANCH=1
                ALLOWED_TOKENS="$2"
                shift 2
            else
                echo "Error: --allowed_tokens requires a comma-separated list (e.g. '-1.0,0.0')." >&2
                exit 1
            fi
            ;;
        --warm_start|--warm-start|--warm_start_policy)
            if [ -n "${2:-}" ]; then
                WARM_START_CKPT="$2"
                shift 2
            else
                echo "Error: --warm_start requires a checkpoint path." >&2
                exit 1
            fi
            ;;
        --reset_log_std|--reset-log-std)
            if [ -n "${2:-}" ]; then
                RESET_LOG_STD="$2"
                shift 2
            else
                echo "Error: --reset_log_std requires a numeric value (e.g. -0.5)." >&2
                exit 1
            fi
            ;;
        --reset_depth_weights|--reset-depth-weights)
            RESET_DEPTH_WEIGHTS=1
            shift
            ;;
        --reset_pass_weights|--reset-pass-weights)
            RESET_PASS_WEIGHTS=1
            shift
            ;;
        --go_signal|--go-signal|--enable_go_signal|--enable-go-signal|--phase2|--phase-2)
            ENABLE_GO_SIGNAL=1
            shift
            ;;
        --phase3|--phase-3|--intersection_server|--intersection-server)
            MULTI_BRANCH=1
            ENABLE_GO_SIGNAL=1
            INTERSECTION_SERVER=1
            shift
            ;;
        --enable_depth|--enable-depth|--depth)
            ENABLE_DEPTH=1
            shift
            ;;
        --traffic_stage|--traffic-stage)
            if [ -n "${2:-}" ] && [[ "$2" =~ ^[0-3]$ ]]; then
                TRAFFIC_STAGE="$2"
                if [ "$TRAFFIC_STAGE" -gt 0 ]; then
                    MULTI_BRANCH=1
                fi
                shift 2
            else
                echo "Error: --traffic_stage requires an integer in 0..3." >&2
                exit 1
            fi
            ;;
        --marl)
            MARL_MODE=1
            MULTI_BRANCH=1
            ENABLE_GO_SIGNAL=1
            INTERSECTION_SERVER=1
            ENABLE_DEPTH=1
            shift
            ;;
        --num_agents|--num-agents)
            if [ -n "${2:-}" ] && [[ "$2" =~ ^[23]$ ]]; then
                MARL_NUM_AGENTS="$2"
                shift 2
            else
                echo "Error: --num_agents requires 2 or 3." >&2
                exit 1
            fi
            ;;
        --marl_stage|--marl-stage)
            if [ -n "${2:-}" ] && [[ "$2" =~ ^[1-3]$ ]]; then
                MARL_STAGE="$2"
                shift 2
            else
                echo "Error: --marl_stage requires an integer in 1..3." >&2
                exit 1
            fi
            ;;
        --unarbitrated_prob|--unarbitrated-prob)
            if [ -n "${2:-}" ] && [[ "$2" =~ ^([0-9]+(\.[0-9]*)?|\.[0-9]+)$ ]]; then
                MARL_UNARBITRATED_PROB="$2"
                shift 2
            else
                echo "Error: --unarbitrated_prob requires a float in [0.0, 1.0]." >&2
                exit 1
            fi
            ;;
        --resume)
            if [ -n "${2:-}" ]; then
                EXPLICIT_CKPT="$2"
                shift 2
            else
                echo "Error: --resume requires a checkpoint path." >&2
                exit 1
            fi
            ;;
        --vision_mode|--vision-mode)
            if [ -n "${2:-}" ]; then
                VISION_MODE="$2"
                shift 2
            else
                echo "Error: --vision_mode requires 'rgb' or 'yuv'." >&2
                exit 1
            fi
            ;;
        -*)
            echo "Error: Unknown option '$1'" >&2
            exit 1
            ;;
        *)
            EXPLICIT_CKPT="$1"
            shift
            ;;
    esac
done

# Kill any existing training session using bracket-escaped regexes
tmux kill-session -t training 2>/dev/null || true
pkill -f "[t]rain_policy.py" 2>/dev/null || true
pkill -f "[t]rain_skrl.py" 2>/dev/null || true
pkill -f "[t]rain_marl.py" 2>/dev/null || true

# Resolve active branch and log paths without falling back to stale legacy logs
mkdir -p logs
LOG_FILE="logs/skrl_phase1.log"
if [ -f "$LOG_FILE" ]; then
    mv "$LOG_FILE" "logs/skrl_phase1_$(date +%Y%m%d_%H%M%S).log"
fi

BRANCH=$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo "main")
BRANCH_TAG=$(echo "$BRANCH" | tr '/' '_')
LOG_SUFFIX=""
if [ "$MARL_MODE" = "1" ]; then
    LOG_SUFFIX="m008_marl"
    LOG_SUBDIR="logs/ppo_skrl_${BRANCH_TAG}_${LOG_SUFFIX}"
elif [ "$ENABLE_DEPTH" = "1" ] || [ "${TRAFFIC_STAGE:-0}" -gt 0 ]; then
    LOG_SUFFIX="m007_traffic"
    LOG_SUBDIR="logs/ppo_skrl_${BRANCH_TAG}_${LOG_SUFFIX}"
elif [ "$MULTI_BRANCH" = "1" ]; then
    LOG_SUFFIX="m006_3loop"
    LOG_SUBDIR="logs/ppo_skrl_${BRANCH_TAG}_${LOG_SUFFIX}"
else
    LOG_SUBDIR="logs/ppo_skrl_${BRANCH_TAG}"
fi

# Create a new tmux session named 'training' in the background
tmux new-session -d -s training

# Resolve checkpoint or fresh start
if [ -n "$WARM_START_CKPT" ]; then
    LATEST_CKPT=""
    echo "Warm-starting policy weights from: $WARM_START_CKPT (multi_branch=$MULTI_BRANCH, allowed_tokens=$ALLOWED_TOKENS, vision_mode=$VISION_MODE)"
elif [ "$FRESH_START" = "1" ]; then
    LATEST_CKPT=""
    ./venv/bin/python - "$LOG_SUBDIR" <<'PYEOF'
import json, os, sys, time
from pathlib import Path
log_subdir = sys.argv[1]
audited = []
if os.path.isdir(log_subdir):
    for root, _, files in os.walk(log_subdir):
        for f in files:
            if f.startswith("agent_") and f.endswith(".pt"):
                p = Path(root) / f
                run_dir = p.parent.parent if p.parent.name == "checkpoints" else p.parent
                audited.append(f"{run_dir.name}/{p.name}")
os.makedirs("logs", exist_ok=True)
with open("logs/sentinel_state.json", "w") as fp:
    json.dump({"audited_checkpoints": sorted(set(audited)), "session_start_time": time.time()}, fp, indent=2)
PYEOF
    echo "Starting clean training from step 0 (fresh start, vision_mode=$VISION_MODE)."
elif [ -n "$EXPLICIT_CKPT" ]; then
    LATEST_CKPT="$EXPLICIT_CKPT"
else
    if [ -d "$LOG_SUBDIR" ]; then
        LATEST_CKPT=$(find "$LOG_SUBDIR" -name "agent_*.pt" ! -path "*corrupted*" -printf "%T@ %p\n" 2>/dev/null | sort -n | tail -n 1 | awk '{print $2}')
        if [ -z "$LATEST_CKPT" ]; then
            LATEST_CKPT=$(find "$LOG_SUBDIR" -name "best_agent.pt" ! -path "*corrupted*" -printf "%T@ %p\n" 2>/dev/null | sort -n | tail -n 1 | awk '{print $2}')
        fi
    else
        LATEST_CKPT=""
    fi
    if [ -z "$LATEST_CKPT" ]; then
        echo "No active checkpoints found in $LOG_SUBDIR. Starting fresh training (vision_mode=$VISION_MODE)."
    fi
fi

ENV_EXPORTS="export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True; export PYTHONUNBUFFERED=1;"
SENTINEL_ENV=""
if [ "$MULTI_BRANCH" = "1" ]; then
    ENV_EXPORTS="$ENV_EXPORTS export ARCPRO_RANDOMIZE_TURN_TOKENS=1; export ARCPRO_THREE_LOOP_GRAPH=1; export ARCPRO_ALLOWED_TOKENS=\"$ALLOWED_TOKENS\"; export ARCPRO_EPISODE_LENGTH_S=\"${ARCPRO_EPISODE_LENGTH_S:-180.0}\";"
    SENTINEL_ENV="ARCPRO_RANDOMIZE_TURN_TOKENS=1 ARCPRO_THREE_LOOP_GRAPH=1 ARCPRO_ALLOWED_TOKENS=\"$ALLOWED_TOKENS\" ARCPRO_EPISODE_LENGTH_S=\"${ARCPRO_EPISODE_LENGTH_S:-180.0}\" "
fi
if [ "$ENABLE_GO_SIGNAL" = "1" ]; then
    ENV_EXPORTS="$ENV_EXPORTS export ARCPRO_ENABLE_GO_SIGNAL=1;"
    SENTINEL_ENV="${SENTINEL_ENV}ARCPRO_ENABLE_GO_SIGNAL=1 "
fi
if [ "$INTERSECTION_SERVER" = "1" ]; then
    ENV_EXPORTS="$ENV_EXPORTS export ARCPRO_INTERSECTION_SERVER=1;"
    SENTINEL_ENV="${SENTINEL_ENV}ARCPRO_INTERSECTION_SERVER=1 "
fi
if [ "$ENABLE_DEPTH" = "1" ]; then
    ENV_EXPORTS="$ENV_EXPORTS export ARCPRO_ENABLE_DEPTH=1;"
    SENTINEL_ENV="${SENTINEL_ENV}ARCPRO_ENABLE_DEPTH=1 "
fi
if [ "${TRAFFIC_STAGE:-0}" -gt 0 ] && [ "$MARL_MODE" != "1" ]; then
    ENV_EXPORTS="$ENV_EXPORTS export ARCPRO_TRAFFIC_STAGE=$TRAFFIC_STAGE;"
    SENTINEL_ENV="${SENTINEL_ENV}ARCPRO_TRAFFIC_STAGE=$TRAFFIC_STAGE "
fi
if [ "$MARL_MODE" = "1" ]; then
    if [ -z "$MARL_UNARBITRATED_PROB" ]; then
        if [ "$MARL_STAGE" -ge 2 ]; then
            MARL_UNARBITRATED_PROB="0.5"
        else
            MARL_UNARBITRATED_PROB="0.0"
        fi
    fi
    NUM_ENVS=$((48 / MARL_NUM_AGENTS))
    TRAIN_SCRIPT="arcproLab/scripts/train_marl.py"
    ENV_EXPORTS="$ENV_EXPORTS export ARCPRO_MARL_NUM_AGENTS=$MARL_NUM_AGENTS; export ARCPRO_MARL_STAGE=$MARL_STAGE; export ARCPRO_UNARBITRATED_PROB=$MARL_UNARBITRATED_PROB;"
    SENTINEL_ENV="${SENTINEL_ENV}ARCPRO_MARL_NUM_AGENTS=$MARL_NUM_AGENTS ARCPRO_MARL_STAGE=$MARL_STAGE ARCPRO_UNARBITRATED_PROB=$MARL_UNARBITRATED_PROB "
else
    NUM_ENVS=48
    TRAIN_SCRIPT="arcproLab/scripts/train_skrl.py"
fi
if [ -n "$WARM_START_CKPT" ]; then
    SENTINEL_ENV="${SENTINEL_ENV}ARCPRO_WARM_START_CKPT=\"$WARM_START_CKPT\" "
fi
if [ -n "$RESET_LOG_STD" ]; then
    SENTINEL_ENV="${SENTINEL_ENV}ARCPRO_RESET_LOG_STD=\"$RESET_LOG_STD\" "
fi

TRAIN_FLAGS="--vision_mode $VISION_MODE"
if [ -n "$LOG_SUFFIX" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --log_suffix $LOG_SUFFIX"
fi
if [ "$MARL_MODE" = "1" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --num_agents $MARL_NUM_AGENTS --marl_stage $MARL_STAGE --unarbitrated_prob $MARL_UNARBITRATED_PROB --enable_depth"
else
    if [ "$ENABLE_DEPTH" = "1" ]; then
        TRAIN_FLAGS="$TRAIN_FLAGS --enable_depth"
    fi
    if [ "${TRAFFIC_STAGE:-0}" -gt 0 ]; then
        TRAIN_FLAGS="$TRAIN_FLAGS --traffic_stage $TRAFFIC_STAGE"
    fi
fi
if [ -n "$WARM_START_CKPT" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --warm_start_policy $WARM_START_CKPT"
elif [ "$FRESH_START" = "1" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --fresh"
elif [ -n "$LATEST_CKPT" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --resume $LATEST_CKPT"
    echo "Resuming training from checkpoint: $LATEST_CKPT (vision_mode=$VISION_MODE)"
fi
if [ -n "$RESET_LOG_STD" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --reset_log_std $RESET_LOG_STD"
fi
if [ "$RESET_DEPTH_WEIGHTS" = "1" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --reset_depth_weights"
fi
if [ "$RESET_PASS_WEIGHTS" = "1" ]; then
    TRAIN_FLAGS="$TRAIN_FLAGS --reset_pass_weights"
fi

# Pane 0: Start the actual training, pipe output to tee so it logs AND shows on screen
tmux send-keys -t training:0.0 "$ENV_EXPORTS /home/arika/IsaacLab/isaaclab.sh -p $TRAIN_SCRIPT --num_envs $NUM_ENVS --headless --enable_cameras --total_timesteps 5000000 $TRAIN_FLAGS 2>&1 | tee $LOG_FILE; echo 'Training process finished with exit code '\$?; bash" C-m

# Pane 1: Split vertically and start the autonomous self-healing sentinel with explicit log paths
tmux split-window -t training:0 -v
tmux send-keys -t training:0.1 "sleep 20 && ${SENTINEL_ENV}./venv/bin/python arcproLab/scripts/autonomous_sentinel.py --daemon --interval 30.0 --log-dir $LOG_SUBDIR --log-file $LOG_FILE" C-m

echo "Started ${NUM_ENVS}-env SKRL training (script=$TRAIN_SCRIPT, marl=$MARL_MODE, num_agents=$MARL_NUM_AGENTS, marl_stage=$MARL_STAGE, vision_mode=$VISION_MODE, multi_branch=$MULTI_BRANCH, go_signal=$ENABLE_GO_SIGNAL, intersection_server=$INTERSECTION_SERVER, enable_depth=$ENABLE_DEPTH, traffic_stage=$TRAFFIC_STAGE, log_dir=$LOG_SUBDIR) + autonomous sentinel in tmux."
echo "Run 'tmux attach -t training' to view it live!"
