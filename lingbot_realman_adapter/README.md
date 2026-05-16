# LingBot RealMan Adapter

This folder adds a compatibility layer between:

- `Robbyant/lingbot-vla` / `lingbot-vla-4b-depth`
- this repo's RealMan RS2 raw TCP JSON control path

It is designed around the upstream LingBot deployment server:

- `python -m deploy.lingbot_vla_policy --model_path ... --port 8006`

The upstream server exposes a websocket interface and expects observations containing:

- `image`
- `state`
- `prompt`
- a `reset=True, robo_name=...` handshake to load a robot config

## What this adapter does

- fetches camera images from the RS2 / Orin HTTP camera endpoints
- reads current RealMan arm joint state over raw TCP JSON
- pads the single-arm RS2 state into a LingBot-compatible dual-arm-shaped vector
- sends observations to the LingBot websocket policy server
- decodes returned action chunks
- executes only the primary 7-joint + gripper branch on the RealMan arm

## Important limitation

This makes the transport and I/O **compatible**. It does **not** guarantee that an arbitrary LingBot checkpoint will behave well on RS2.

Why:

- the public LingBot checkpoints are trained around their own robot configs and datasets
- RS2 needs either:
  - post-training / fine-tuning on RealMan-compatible data, or
  - a very close robot morphology and observation schema

So this folder gives you the runtime adapter and robot config bridge. It does not magically solve policy mismatch.

## Files

- `run_realman_lingbot.py`: main runtime loop
- `realman_transport.py`: raw RealMan TCP JSON client
- `policy_client.py`: websocket client for LingBot policy server
- `camera_io.py`: image fetching helpers
- `robot_configs/realman_rs2_compat.yaml`: LingBot robot config for this adapter
- `config.realman_rs2.example.yaml`: example runtime config

## Upstream assumptions verified

From upstream `lingbot_vla_policy.py`:

- server is websocket-based
- reset path is `dict(reset=True, robo_name=...)`
- inference consumes image/state/prompt-style observations
- robot config is loaded from `configs/robot_configs/{robo_name}.yaml`

## Installation

### 1. RealMan adapter environment

```bash
cd /Users/kaushiksivakumar/workspace/realman
source venv/bin/activate
pip install -r lingbot_realman_adapter/requirements.txt
```

### 2. LingBot environment

On the Linux GPU machine or Orin running LingBot:

```bash
git clone https://github.com/Robbyant/lingbot-vla.git
cd lingbot-vla
bash install.sh
python3 scripts/download_hf_model.py --repo_id robbyant/lingbot-vla-4b-depth --local_dir lingbot-vla-4b-depth
```

### 3. Copy the robot config into LingBot

Copy this repo's robot config file into the LingBot repo:

```bash
cp /Users/kaushiksivakumar/workspace/realman/lingbot_realman_adapter/robot_configs/realman_rs2_compat.yaml \
   /path/to/lingbot-vla/configs/robot_configs/realman_rs2_compat.yaml
```

## Start LingBot server

On the LingBot machine:

```bash
cd /path/to/lingbot-vla
export QWEN25_PATH=path_to_Qwen2.5-VL-3B-Instruct
python -m deploy.lingbot_vla_policy \
  --model_path /path/to/lingbot-vla-4b-depth \
  --use_compile \
  --use_length 25 \
  --port 8006
```

## Run the RealMan adapter

Copy the example config:

```bash
cp lingbot_realman_adapter/config.realman_rs2.example.yaml lingbot_realman_adapter/config.realman_rs2.yaml
```

Edit it for your network and prompts.

Then run:

```bash
python lingbot_realman_adapter/run_realman_lingbot.py \
  --config lingbot_realman_adapter/config.realman_rs2.yaml
```

## Dry-run vs execute

Default mode is dry-run. It will:

- fetch observations
- call the LingBot policy server
- print the decoded arm action

To actually send motions:

```bash
python lingbot_realman_adapter/run_realman_lingbot.py \
  --config lingbot_realman_adapter/config.realman_rs2.yaml \
  --execute
```

## macOS CPU-only integration test

If you only want to test the adapter plumbing on a Mac without running the real LingBot model, use:

```bash
sed -n '1,220p' lingbot_realman_adapter/mac_cpu_test/README.md
```

That path uses a mock LingBot-compatible websocket server and is meant for protocol validation only.

## Safety

- The adapter clamps to the first 7 joints plus one gripper scalar from the returned action.
- Secondary arm output from LingBot is ignored.
- Add workspace limits before repeated real runs if you plan to use this seriously.
