"""Read the exported trinary maps using the actual Humble Nav2 map server."""
import json
from pathlib import Path
import signal
import subprocess
import sys

import numpy as np
import rclpy
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import LoadMap
from nav.fleet_frontier import merge
from study.deploy05.save_map import save_map

HERE=Path(__file__).resolve().parent


def call(node,client,request):
    if not client.wait_for_service(timeout_sec=8.):
        raise RuntimeError(client.srv_name)
    future=client.call_async(request)
    rclpy.spin_until_future_complete(node,future,timeout_sec=8.)
    if not future.done():
        raise TimeoutError(client.srv_name)
    return future.result()


def run(names):
    for name in names:
        if not (HERE/'maps'/name).exists():
            save_map(HERE/name,HERE/'maps'/name)
    rclpy.init(args=[])
    node=rclpy.create_node('verify_grid')
    transition=node.create_client(ChangeState,'/map_server/change_state')
    load=node.create_client(LoadMap,'/map_server/load_map')
    check=[]
    with (HERE/'maps/server.log').open('w') as f:
        process=subprocess.Popen(['/opt/ros/humble/lib/nav2_map_server/map_server',
            '--ros-args','-p','yaml_filename:='+str(HERE/'maps'/names[0]/'map.yaml')],
            stdout=f,stderr=subprocess.STDOUT)
        try:
            for step in (1,3):
                request=ChangeState.Request()
                request.transition.id=step
                if not call(node,transition,request).success:
                    raise RuntimeError('Map server lifecycle failed')
            for name in names:
                path=HERE/'maps'/name/'map.yaml'
                reply=call(node,load,LoadMap.Request(map_url=str(path)))
                if reply.result!=0:
                    raise ValueError(f'Map server rejected {name} with {reply.result}')
                grid=reply.map
                saved=json.loads((HERE/name/'received.json').read_text())
                cells,_,origin,res=merge(*[{int(k):v for k,v in saved[key].items()}
                                            for key in ('grids','starts')])
                info=grid.info
                match=(cells.shape==(info.height,info.width)
                      and np.array_equal(cells.ravel(),np.asarray(grid.data))
                      and np.allclose(origin,[info.origin.position.x,info.origin.position.y],atol=1e-6,rtol=0)
                      and abs(info.resolution-res)<1.e-7)
                check.append(dict(name=name,width=info.width,height=info.height,cells=cells.size,
                           resolution=info.resolution,match=bool(match)))
                if not match:
                    raise ValueError(f'Map mismatch for {name}')
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=10)
            node.destroy_node()
            rclpy.shutdown()
    (HERE/'maps/reload.json').write_text(json.dumps(check,indent=2))
    print(check)


if __name__=='__main__':
    run(sys.argv[1:])
