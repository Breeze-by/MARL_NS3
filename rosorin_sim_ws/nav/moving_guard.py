"""Optional fleet motion hold. Inputs are only local raw scan and odometry.

Track compact, separated returns in odom coordinates across consecutive scans.
A hold cannot release a chassis latch. No object paths or world poses are used.
"""
import cmath
import math

# Robot URDF x/y from base_footprint through base_link to lidar_frame.
LASER = complex(-.00519+.011476,.000028+.00007415)
HOLD_NS = 1_500_000_000


def clusters(scan, origin, rotation):
    """Bound small objects, separating edges at real discontinuities."""
    runs = []
    run = []
    for i,r in enumerate(scan.ranges):
        if not scan.range_min<=r<=min(2.,scan.range_max):
            run = []
            continue
        p = cmath.rect(r,scan.angle_min+scan.angle_increment*i)
        if not run or abs(p-run[-1])>.085:
            run = []
            runs.append(run)
        run.append(p)
    if len(runs)>1 and abs(runs[-1][-1]-runs[0][0])<=.085:
        runs[0] = runs.pop()+runs[0]
    found=[]
    for run in runs:
        if len(run)<5 or max(map(abs,run))>1.75:
            continue
        pts=[rotation*p for p in run]
        xs=[p.real for p in pts]
        ys=[p.imag for p in pts]
        w,h=max(xs)-min(xs),max(ys)-min(ys)
        width=math.hypot(w,h)
        if .045<=width<=.65:
            center=origin+complex(min(xs)+w/2,min(ys)+h/2)
            found.append((center,width,(origin+pts[0],origin+pts[-1])))
    return found


class MovingGuard:
    def __init__(self, *, edges=False):
        self.edges=edges
        self.history=[]
        self.until=0
        self.pose=None
        self.speed=math.inf
        self.spin_clear=False
        self.spinning=False

    def odom(self, msg, stamp):
        p=msg.pose.pose
        q=p.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))
        self.pose=stamp,complex(p.position.x,p.position.y),cmath.rect(1.,yaw)
        self.speed=math.hypot(msg.twist.twist.linear.x,msg.twist.twist.linear.y)

    def spin_allowed(self, now):
        return (self.spin_clear and self.speed<=.015 and
                0<=now-self.history[-1][0]<200_000_000)

    def observe(self, msg, stamp):
        # A complete MS200 scan arrives ~90 ms after its first ray. The
        # latest EKF pose is near the middle of that interval.
        self.spin_clear=False
        if self.pose is None or abs(self.pose[0]-stamp-45_000_000)>80_000_000:
            self.history.clear()
            return None
        _,base,rot=self.pose
        origin=base+rot*LASER
        current=clusters(msg,origin,rot)
        if self.history and not 80_000_000<=stamp-self.history[-1][0]<=120_000_000:
            self.history.clear()
        self.history=(self.history+[(stamp,current)])[-3:]
        if len(self.history)<3:
            return None
        # Only an exception to the extra motion hold, never to the ordinary
        # gate or Nav2 collision checks. Insist on a full valid scan and
        # test the swept circle against every observed compact track.
        self.spin_clear=(bool(current) and len(msg.ranges)==450 and
                         all(.34<=r<=msg.range_max for r in msg.ranges))
        event=None
        for center,width,bounds in current:
            chain=[center]
            prior=bounds
            for _,objects in reversed(self.history[:-1]):
                candidates=[(p,ends) for p,w,ends in objects if abs(width-w)<.15 and abs(chain[-1]-p)<.19]
                if not candidates:
                    break
                matched,prior=min(candidates,key=lambda item:abs(item[0]-chain[-1]))
                chain.append(matched)
            if len(chain)<3:
                self.spin_clear=False
                continue
            a,b=chain[0]-chain[1],chain[1]-chain[2]
            elapsed=(stamp-self.history[0][0])/1e9
            velocity=(a+b)/elapsed
            delta=center-base
            nearest = max(0.,min(1.2,-(delta*velocity.conjugate()).real /
                               max(abs(velocity)**2,1e-12)))
            # 0.21 m encloses all four corners throughout a spin. Include
            # the object's extent and 4 cm of range / tracking allowance.
            if abs(delta+nearest*velocity)<=.21+.5*width+.04:
                self.spin_clear=False
            # Reject one-scan edge changes and isolated sensor noise.
            if (min(abs(a),abs(b))<.012 or
                    (a*b.conjugate()).real < .5*abs(a)*abs(b)):
                continue
            local=(center-origin)*rot.conjugate()
            speed=velocity*rot.conjugate()
            # An object accelerating from rest can approach from the side
            # while the car advances into its future sweep. Extend only
            # for two consistent inward displacements in odom coordinates.
            closing = (abs(delta)<1.35 and abs(velocity)>=.17 and
                       all((delta*d.conjugate()).real < -.65*abs(delta)*abs(d)
                           for d in (a,b)))
            if not closing and abs(velocity)<.23:
                continue
            if self.edges:
                # Reject an apparent translation caused by revealing just one
                # end of a fixed wall. The endpoint order can swap at angle 0.
                motion=a+b
                def along(pair):
                    return sorted((p*motion.conjugate()).real for p in pair)
                if min(p-q for p,q in zip(along(bounds),along(prior))) < .25*abs(motion)**2:
                    continue
            lo,hi=0.,2.5 if closing else 1.2
            half_strip=.42 if closing else .27
            for x,v,margin in ((local.real,speed.real,.80),(local.imag,speed.imag,half_strip)):
                edge=margin+.5*width
                if abs(v)<1e-6:
                    if abs(x)>edge:
                        hi=-1.
                else:
                    u,w=(-edge-x)/v,(edge-x)/v
                    lo,hi=max(lo,min(u,w)),min(hi,max(u,w))
            if lo<=hi:
                new_hold=stamp>=self.until
                self.until=stamp+HOLD_NS
                if new_hold:
                    event=(round(abs(local),3),round(abs(speed),3),round(lo,3))
        return event
