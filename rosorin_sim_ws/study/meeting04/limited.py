"""Positive control only. Restrict the HQ return planner to received cells within 5 m."""
import sys
import numpy as np
from study.meeting04.confirm import Confirm, main
from study.meeting04.viewpoint import Observing


class Limited(Observing):
    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if self.phase in ('park','return') and not drain:
            i=self.other
            old=grids[i]
            data=np.array(old['cells']).reshape(-1,old['width'])
            y,x=np.ogrid[:data.shape[0],:data.shape[1]]
            x=old['x']+(x+.5)*old['res']-states[i]['x']
            y=old['y']+(y+.5)*old['res']-states[i]['y']
            data[x*x+y*y>5.**2]=-1
            grids=grids.copy()
            grids[i]=dict(old,cells=data.ravel())
            if not getattr(self,'limited',False):
                log.append([t,i,'test_return_map_radius_m',5.])
                self.limited=True
        return super().step(t,states,grids,pending,send,log,drain=drain)


if __name__=='__main__':
    if '--original' in sys.argv:
        sys.argv.remove('--original')
        main(Limited)
    else:
        main(Limited,Confirm)
