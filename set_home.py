import argparse

from command_server import APIError, RemoteController
from rpc_client import MasterPiRPCClient

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Move to the saved home pose through MasterPi RPC")
    parser.add_argument("--rpc-port", type=int, default=9030)
    args = parser.parse_args()
    controller = RemoteController(MasterPiRPCClient(port=args.rpc_port))
    # Same PWM targets as before: 2500, 1336, 2460, 1529, 1480.
    try:
        controller.execute(lambda: controller.set_angles({
            "J1": 90, "J3": -14.76, "J4": 86.4, "J5": 2.61, "J6": -1.8,
        }), may_move=True)
    except APIError as exc:
        parser.error(str(exc))
