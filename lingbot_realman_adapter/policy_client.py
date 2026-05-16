import logging
import time
from typing import Any

import msgpack_numpy as m
import websockets.sync.client


class LingBotWebsocketClient:
    def __init__(self, host: str, port: int):
        self._uri = f"ws://{host}:{port}"
        self._conn, self._metadata = self._wait_for_server()

    @property
    def metadata(self) -> dict[str, Any]:
        return self._metadata

    def _wait_for_server(self):
        logging.info("Waiting for LingBot server at %s", self._uri)
        while True:
            try:
                conn = websockets.sync.client.connect(
                    self._uri, compression=None, max_size=None
                )
                metadata = m.unpackb(conn.recv())
                return conn, metadata
            except ConnectionRefusedError:
                time.sleep(2)

    def infer(self, observation: dict[str, Any]) -> dict[str, Any]:
        self._conn.send(m.packb(observation))
        response = self._conn.recv()
        if isinstance(response, str):
            raise RuntimeError(f"LingBot server error:\n{response}")
        return m.unpackb(response)

    def reset(self, robo_name: str):
        return self.infer({"reset": True, "robo_name": robo_name})
