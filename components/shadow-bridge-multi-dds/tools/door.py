"""Send a DoorControl command through the same Ice adapter used by tour agents."""
import argparse
import time
from pathlib import Path

import Ice

Ice.loadSlice(str(Path(__file__).resolve().parents[1] / "generated/DoorControl.ice"))
import RoboCompDoorControl as Door


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["list", "open", "close"])
    parser.add_argument("door", nargs="?")
    parser.add_argument("--degrees", type=float, default=90)
    parser.add_argument("--endpoint", default="doorcontrol:tcp -h 127.0.0.1 -p 10017")
    args = parser.parse_args()
    with Ice.initialize([]) as ice:
        proxy = Door.DoorControlPrx.checkedCast(
            ice.stringToProxy(args.endpoint).ice_invocationTimeout(2500)
        )
        if not proxy:
            parser.error("DoorControl adapter not found")
        refs = {ref.id: ref for ref in proxy.getCapabilities().doors}
        if args.action == "list":
            for name, ref in refs.items():
                print(f"{name}  ({ref.pose.x:.0f}, {ref.pose.y:.0f}) mm  yaw {ref.pose.angle:.4f} rad")
            return
        if args.door not in refs:
            parser.error(f"Choose one of {list(refs)}")
        if not 0.06 <= args.degrees <= 180:
            parser.error("Use an aperture between 0.06 and 180 degrees")
        request = Door.DoorRequest()
        request.doorId = args.door
        request.door = refs[args.door]
        request.action = Door.DoorAction.OpenDoor if args.action == "open" else Door.DoorAction.CloseDoor
        request.apertureHint = -args.degrees * 3.141592653589793 / 180
        request.purpose = "ThreeRooms tour"
        start = time.monotonic()
        ack = proxy.requestDoor(request)
        if not ack.accepted:
            raise SystemExit(f"Refused {ack.refusal}")
        while time.monotonic() - start < 30:
            state = proxy.getRequestStatus(ack.requestId).state
            if state == Door.RequestState.Delivered:
                print(f"{args.door} {args.action} delivered in {time.monotonic()-start:.2f} s")
                return
            if state == Door.RequestState.Aborted:
                raise SystemExit("Request aborted")
            time.sleep(0.05)
        raise SystemExit("Door motion timed out")


if __name__ == "__main__":
    main()
