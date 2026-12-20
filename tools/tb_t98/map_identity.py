"""Bind the original navigation publisher, D0 capture and car relay to one grid."""
from hashlib import sha256
import json
from pathlib import Path
from struct import pack
import sys
from unittest.mock import patch


def grid_identity(grid):
    # DDS serializers need not agree on padding. Compare the complete typed
    # OccupancyGrid contents, including the map lattice and both source times.
    header, info = grid.header, grid.info
    p, q = info.origin.position, info.origin.orientation
    digest = sha256(pack('!iIiIfII7d', header.stamp.sec, header.stamp.nanosec,
                         info.map_load_time.sec, info.map_load_time.nanosec,
                         info.resolution, info.width, info.height,
                         p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    digest.update(header.frame_id.encode())
    digest.update(grid.data)
    return digest.hexdigest()


class GridTrace:
    """Extend the existing single-threaded trace without another DDS take."""
    def __init__(self, stream):
        self.stream = stream
        self.grid = None

    def write(self, line):
        row = json.loads(line)
        if row.get('phase') == 'shared_navigation':
            row['grid_identity'] = grid_identity(self.grid)
            self.grid = None
            line = json.dumps(row)+'\n'
        self.stream.write(line)

    def close(self):
        self.stream.close()


def install_relay(shared, node, stream, robot):
    trace = GridTrace(stream)
    create = node.create_subscription

    def subscribe(typ, topic, callback, qos):
        if topic != shared.link_topic(robot):
            return create(typ,topic,callback,qos)

        def receive(grid):
            trace.grid = grid
            callback(grid)
        return create(typ,topic,receive,qos)

    with patch.object(node,'create_subscription',subscribe):
        shared.install_robot_relay(node,trace)


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'net01'))
    import shared_navigation_map as shared
    original = shared.merge_node

    def merge_node(revision, transported):
        node = original(revision, transported)
        node.trace = GridTrace(node.trace)
        publish = node.publish_navigation

        def publish_navigation(index, grid, phase, sources):
            node.trace.grid = grid
            publish(index,grid,phase,sources)

        node.publish_navigation = publish_navigation
        return node

    with patch.object(shared,'merge_node',merge_node):
        shared.main()


if __name__ == '__main__':
    main()
