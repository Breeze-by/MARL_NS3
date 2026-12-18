"""Mirror raw central callbacks to the observer. No reference or evaluator here."""
from pathlib import Path
import socket
from struct import Struct
import sys


HEADER = Struct('!QQ')  # Zero-based retained CDR index, capture-node ROS clock.


def mirror(retain, sender):
    def retain_and_send(node, body, row):
        retain(node, body, row)
        if sender.fileno() < 0:
            return
        header = HEADER.pack(len(node.central_map_captures) - 1, row['capture_node_sim_ns'])
        try:
            sender.sendmsg([header, body], [], socket.MSG_DONTWAIT)
        except OSError as exc:
            # Never block or retry a gateway callback. EOF fails the observer's run.
            sender.close()
            node.record('t98_mirror_error', detail=str(exc))
    return retain_and_send


def main():
    repo = Path(__file__).resolve().parents[2]
    production = repo / 'net01e/followup01'
    sender = socket.socket(fileno=int(sys.argv.pop(1)))
    sender.set_inheritable(False)
    sys.argv[0] = str(production / 'production_gateway.py')
    sys.path[:1] = [str(production), str(repo / 'net01'), str(repo)]
    import production_gateway
    from comparison_direct_gateway import ComparisonDirectReferenceGateway as Direct

    Direct.retain_central_map = mirror(Direct.retain_central_map, sender)
    with sender:
        return production_gateway.main()


if __name__ == '__main__':
    raise SystemExit(main())
