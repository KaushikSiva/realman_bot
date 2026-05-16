import argparse
import asyncio
import http
import traceback

import msgpack_numpy as m
import numpy as np
import websockets
import websockets.asyncio.server as ws_server
import websockets.frames


class MockLingBotPolicy:
    def __init__(self):
        self.last_state = None
        self.last_robo_name = None

    def infer(self, obs: dict):
        if obs.get("reset"):
            self.last_robo_name = obs.get("robo_name")
            return {"action": None, "reset_ack": True, "robo_name": self.last_robo_name}

        state = np.asarray(obs["state"], dtype=np.float32)
        self.last_state = state.copy()

        if state.shape[0] < 16:
            raise RuntimeError(f"Expected state vector of length >= 16, got {state.shape[0]}")

        # Return a no-op action chunk that mirrors the current primary arm + gripper.
        # Layout matches the adapter's expected first 16 dims:
        # left arm 7 + left gripper + right arm 7 + right gripper
        action = np.zeros((1, 16), dtype=np.float32)
        action[0, :8] = state[:8]
        action[0, 8:16] = state[8:16]

        return {
            "action": action,
            "mock": True,
            "robo_name": self.last_robo_name,
        }


class MockLingBotServer:
    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.policy = MockLingBotPolicy()
        self.metadata = {
            "server": "mock_lingbot_server",
            "mode": "mac_cpu_test",
            "returns_noop_action": True,
        }

    def serve_forever(self):
        asyncio.run(self.run())

    async def run(self):
        async with ws_server.serve(
            self._handler,
            self.host,
            self.port,
            compression=None,
            max_size=None,
            process_request=self._health_check,
        ) as server:
            await server.serve_forever()

    async def _handler(self, websocket: ws_server.ServerConnection):
        await websocket.send(m.packb(self.metadata))
        while True:
            try:
                obs = m.unpackb(await websocket.recv())
                result = self.policy.infer(obs)
                await websocket.send(m.packb(result))
            except websockets.ConnectionClosed:
                break
            except Exception:
                await websocket.send(traceback.format_exc())
                await websocket.close(
                    code=websockets.frames.CloseCode.INTERNAL_ERROR,
                    reason="Internal server error. Traceback included in previous frame.",
                )
                raise

    def _health_check(self, connection: ws_server.ServerConnection, request: ws_server.Request):
        if request.path == "/healthz":
            return connection.respond(http.HTTPStatus.OK, "OK\n")
        return None


def parse_args():
    parser = argparse.ArgumentParser(
        description="Mock LingBot-compatible websocket server for macOS CPU adapter testing."
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8006)
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    MockLingBotServer(args.host, args.port).serve_forever()
