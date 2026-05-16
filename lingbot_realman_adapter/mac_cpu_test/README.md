# Mac CPU Test

This folder is for **macOS / CPU-only integration testing** of the LingBot adapter.

It does **not** run the real `lingbot-vla-4b-depth` model.

Instead, it gives you:

- a mock LingBot-compatible websocket policy server
- a safe way to test the adapter protocol on a Mac
- validation that `{image, state, prompt}` observations and returned actions flow correctly

## What this tests

- websocket connectivity
- msgpack + numpy payload compatibility
- `reset=True, robo_name=...` flow
- adapter observation formatting
- action decoding in `run_realman_lingbot.py`

## What this does not test

- real LingBot model inference quality
- CUDA/GPU deployment
- RealMan-specific VLA behavior

## Start the mock server

From this repo:

```bash
cd /Users/kaushiksivakumar/workspace/realman
source venv/bin/activate
pip install -r lingbot_realman_adapter/requirements.txt
python lingbot_realman_adapter/mac_cpu_test/mock_lingbot_server.py --port 8006
```

## Create a Mac test config

```bash
cp lingbot_realman_adapter/config.realman_rs2.example.yaml \
   lingbot_realman_adapter/mac_cpu_test/config.realman_rs2.mac_test.yaml
```

Edit the copied file so:

- `policy.host` is `127.0.0.1`
- `policy.port` is `8006`
- `policy.robo_name` is `realman_rs2_compat`

## Run the adapter in dry-run mode

```bash
python lingbot_realman_adapter/run_realman_lingbot.py \
  --config lingbot_realman_adapter/mac_cpu_test/config.realman_rs2.mac_test.yaml
```

This should:

- connect to the mock policy server
- fetch camera images
- read current RealMan state
- print the action returned by the mock server

## Optional live motion test

The mock server returns a no-op arm action by default, meaning it tells the adapter to hold the current joints.

If you still want to verify command transport end-to-end:

```bash
python lingbot_realman_adapter/run_realman_lingbot.py \
  --config lingbot_realman_adapter/mac_cpu_test/config.realman_rs2.mac_test.yaml \
  --execute
```

This should be low risk because the returned action mirrors the current state.

## Why this exists

The upstream `lingbot-vla-4b-depth` stack is GPU/Linux-oriented. The mock server lets you validate the RealMan adapter on a Mac before you try a real LingBot deployment on Linux or Orin.
