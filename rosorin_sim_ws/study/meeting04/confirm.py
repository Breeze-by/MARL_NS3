"""Check two delivered poses before re-tasking the same vehicle at an intermediate stop."""
import math
from study.campaign03.challenge3 import position
from study.campaign03.challenge4 import LIMIT_M
from study.meeting04.reserve import Approach, main
from study.meeting04.viewpoint import Observing


class Confirm(Approach):
    first_pose=None

    def step(self,t,states,grids,pending,send,log,*,drain=False):
        # Do not use simulator poses or the offline stop scorer in this decision.
        target=self.waypoint
        if not self.exploring and self.overlap:
            target=self.overlap[0]  # leader will be sent through immediately
        if target and not drain and not self.interrupted and not self.failed:
            i,seq,xy=target
            s=states[i]
            if s['seq']==seq and s['status']=='succeeded':
                error=math.dist(position(self.starts,states,i),xy)
                if error>LIMIT_M:
                    return 'unconfirmed_position'
                if not self.first_pose or self.first_pose[0]!=seq:
                    self.first_pose=(seq,s['stamp'])
                    log.append([t,i,'arrival_first',seq,s['stamp'],error])
                if s['stamp']-self.first_pose[1]<200_000_000:
                    return
                if len(self.first_pose)==2:
                    log.append([t,i,'arrival_recheck',seq,s['stamp'],error])
                    self.first_pose=(*self.first_pose,True)
        return super().step(t,states,grids,pending,send,log,drain=drain)


if __name__=='__main__':
    main(Observing,Confirm)
