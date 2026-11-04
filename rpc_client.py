"""One-shot JSON-RPC calls to the MasterPi process on the same Raspberry Pi."""

import http.client
import json
import logging
import uuid


LOGGER = logging.getLogger(__name__)
MAX_RESPONSE_BYTES = 65536


class RPCTransportError(RuntimeError):
    pass


def reject_nonfinite(value):
    raise ValueError("Non-finite JSON number: " + value)


class MasterPiRPCClient:
    def __init__(self, port=9030):
        self.port = port

    def call(self, method, params, timeout=5.5):
        identifier = uuid.uuid4().hex
        body = json.dumps({"jsonrpc": "2.0", "id": identifier,
                           "method": method, "params": params}, allow_nan=False)
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=timeout)
        LOGGER.info("MasterPi RPC request method=%s request_id=%s timeout_seconds=%.3f",
                    method, params.get("request_id", "local"), timeout)
        try:
            # A fresh connection, with no redirects, movement retries, or serial fallback.
            connection.request("POST", "/", body, {"Content-Type": "application/json"})
            response = connection.getresponse()
            if response.status != 200:
                raise RPCTransportError("HTTP " + str(response.status))
            raw = response.read(MAX_RESPONSE_BYTES + 1)
            if len(raw) > MAX_RESPONSE_BYTES:
                raise RPCTransportError("RPC response exceeds size limit")
            data = json.loads(raw, parse_constant=reject_nonfinite)
            if (not isinstance(data, dict) or data.get("jsonrpc") != "2.0"
                    or data.get("id") != identifier):
                raise RPCTransportError("Invalid JSON-RPC response or mismatched ID")
            if "error" in data:
                error = data["error"]
                if isinstance(error, dict) and error.get("code") == -32601:
                    raise RPCTransportError("Workcell RPC method missing; install the rpc_server.py extension")
                raise RPCTransportError("MasterPi returned a JSON-RPC error")
            if "result" not in data:
                raise RPCTransportError("JSON-RPC result missing")
            return data["result"]
        except (OSError, http.client.HTTPException, ValueError) as exc:
            raise RPCTransportError(str(exc)) from exc
        finally:
            connection.close()
