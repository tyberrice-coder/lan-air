"""Short, rest-to-rest motions certified against an onboard depth-map snapshot."""
from concurrent.futures import CancelledError
from copy import copy
from dataclasses import dataclass, replace
from math import atan2, ceil, cos, floor, hypot, pi, sin

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .model import FOLDED, GROUND_BASE_Z, OPEN, Sample, World, _footprint, _pose_clear, base_world_z, collision_free
from .planner import (_line, _transfer, _wrap, forward_ground_connection, sample_ground_pieces)
from .tabv_search import ZERO, _air_connector, _Search, _BudgetExceeded, _piece_cost


@dataclass
class LocalStep:
    path: list
    status: str
    reached: bool = False
    subgoal: tuple = None


class LocalPlanner:
    def __init__(self, cfg, horizon=1.15):
        self.cfg = cfg
        self.horizon = horizon
        self.reset()

    def reset(self):
        self.views = set()
        self.flight_barrier = None
        self.visits = {}
        self.nudges = 0
        self.viewpoint = None
        self.tried_viewpoints = set()
        self.breadcrumbs = []
        self.returning_to = None
        self.tried_returns = set()
        self.margin_source = self.margin_world = None

    @staticmethod
    def _cell(snapshot, x, y):
        return (floor((x-snapshot.origin[0])/snapshot.resolution),
                floor((y-snapshot.origin[1])/snapshot.resolution))

    def _guide(self, snapshot, current, goal):
        """Optimistic *ranking* through unmapped cells. Never executed as a path."""
        resolution = snapshot.resolution
        top = ceil((GROUND_BASE_Z + _footprint(FOLDED, 0.)[0].zmax)/resolution)
        blocked = (snapshot.grid[:, :, :top] == 1).any(axis=2)
        valid = np.ones_like(blocked) if not blocked.any() else distance_transform_edt(~blocked)*resolution > .20
        shape = valid.shape
        src = self._cell(snapshot, current.x, current.y)
        dest = self._cell(snapshot, *goal[:2])
        if not all(0 <= c < n for c,n in zip(dest, shape)):
            return None, blocked
        ids = np.arange(valid.size).reshape(shape)
        rows, cols, weights = [], [], []
        for dx, dy in ((0,1),(1,0),(1,1),(1,-1)):
            a = (slice(0,shape[0]-dx),slice(max(0,-dy),min(shape[1],shape[1]-dy)))
            b = (slice(dx,shape[0]),slice(max(0,dy),min(shape[1],shape[1]+dy)))
            usable = valid[a] & valid[b]
            rows.append(ids[a][usable])
            cols.append(ids[b][usable])
            weights.append(np.full(rows[-1].size, hypot(dx,dy)*resolution))
        graph = csr_matrix((np.concatenate(weights),(np.concatenate(rows),np.concatenate(cols))),
                           shape=(valid.size, valid.size))
        field = dijkstra(graph, directed=False, indices=ids[dest]).reshape(shape)
        return field, blocked

    def _barrier(self, snapshot, start, goal):
        """Measure an observed obstacle intersecting the direct ground approach."""
        angle = atan2(goal[1]-start.y, goal[0]-start.x)
        dx, dy = cos(angle), sin(angle)
        reach = min(3.1,hypot(goal[0]-start.x,goal[1]-start.y))
        step = snapshot.resolution
        foot_z = GROUND_BASE_Z + _footprint(FOLDED, angle)[0].zmax
        for dist in np.arange(.28, reach, step):
            x, y = start.x+dist*dx, start.y+dist*dy
            def column(offset, shift=0.):
                i,j = self._cell(snapshot, x-dy*offset+shift*dx, y+dx*offset+shift*dy)
                if 0 <= i < snapshot.grid.shape[0] and 0 <= j < snapshot.grid.shape[1]:
                    return np.flatnonzero(snapshot.grid[i,j,:] == 1)
                return np.array([], dtype=int)
            hits = column(0)
            if not len(hits) or (hits[0]+.5)*step > foot_z:
                continue
            # A single post still has ground approaches. Use flight only at a
            # broad observed obstruction; the full 3-D map certifies every edge.
            def low_hit(off):
                for shift in np.arange(-.55,.56,step*.6):
                    c = column(off,shift)
                    if len(c) and (c[0]+.5)*step <= foot_z:
                        return True
                return False
            if all(low_hit(off) for off in (-.48, -.23, .23, .48)):
                low = (snapshot.grid[:,:,:ceil(foot_z/step)] == 1).any(axis=2)
                labels,_ = label(low,structure=np.ones((3,3),dtype=bool))
                i,j = self._cell(snapshot,x,y)
                cells = np.argwhere(labels == labels[i,j])
                nearby = (cells - [i,j]) * step
                nearby = nearby[np.linalg.norm(nearby,axis=1) < 2.25]
                if len(nearby) < 5:
                    continue
                values,axes = np.linalg.eigh(np.cov(nearby.T))
                length = np.ptp(nearby@axes[:,1])
                if length < 1.7 or values[1] < 4*values[0]:
                    return None  # a compact obstacle still admits ground detours
                # Keep the current goal-directed approach instead of rotating
                # all queries onto the same wall normal.
                return (x,y,dx,dy,(hits[-1]+1)*step)
        return None

    def _certify(self, snapshot, start, pieces, status, cancelled, smooth=False):
        if not pieces:
            return None
        world = snapshot.world()
        path = sample_ground_pieces(start, pieces, self.cfg)
        if cancelled and cancelled():
            raise CancelledError()
        if not self._tracked_clear(world,path):
            return None
        if smooth and len(path) >= 5:
            from .tabv_bspline import optimize_trajectory
            optimized = optimize_trajectory(path,world,self.cfg)
            if self._tracked_clear(world,optimized):
                path = optimized
        last = path[-1]
        return LocalStep(path,status,False,(last.x,last.y,last.z,last.yaw))

    def _tracked_clear(self,world,path):
        # The full body must fit in observed space. Extra XY margin covers
        # the 3 mm / .004 rad terminal tracking tolerance at an observed wall.
        if not all(collision_free(world,p,self.cfg) for p in path):
            return False
        source = world.voxels
        if self.margin_source is not source or self.margin_world is None:
            solids = copy(source)
            solids.grid = (source.grid == 1).astype(np.int8)
            solids._prefix = None
            self.margin_source, self.margin_world = source, World(world.bounds,(),solids)
        return all(_pose_clear(self.margin_world,p.x,p.y,base_world_z(p),p.yaw,p.alpha,.005,0.)
                   for p in path)

    def _turn(self, snapshot, start, yaw, cancelled):
        end = replace(start, yaw=_wrap(yaw))
        if abs(_wrap(end.yaw-start.yaw)) < .008:
            return None
        if start.mode == 'GROUND':
            pieces = forward_ground_connection(start,end,self.cfg)
        else:
            pieces = [_line(start,end,'AIR',self.cfg)]
        return self._certify(snapshot,start,pieces,'turning to observe',cancelled)

    def _view_key(self, start, yaw):
        return (round(start.x/.32),round(start.y/.32),round(start.z/.25),round(_wrap(yaw)/(pi/8)) % 16)

    def _scan(self, snapshot, start, bearing, cancelled):
        for offset in (0., pi/4, -pi/4, pi/2, -pi/2, 3*pi/4, -3*pi/4, pi, pi/12, -pi/12):
            yaw = _wrap(bearing+offset)
            key = self._view_key(start,yaw)
            if key in self.views:
                continue
            turn = self._turn(snapshot,start,yaw,cancelled)
            if turn:
                return turn
        if start.mode == 'GROUND':
            # A local minimum can require *increasing* distance to the user's
            # goal. Revisit a previous visible turning area, re-certifying the
            # approach in forward gear against the latest depth observation.
            for xy in reversed(self.breadcrumbs):
                key = tuple(round(a/.35) for a in xy)
                distance = hypot(xy[0]-start.x,xy[1]-start.y)
                if not .8 <= distance <= 2.8 or key in self.tried_returns:
                    continue
                self.tried_returns.add(key)
                self.returning_to = xy
                leg = self._return_to_observed(snapshot,start,cancelled)
                if leg:
                    self.viewpoint = None
                    return leg
        # Initially the fixed lens cannot see the rear swept by a large
        # pivot. Drive forward into a previously observed turning area.
        if start.mode == 'GROUND' and self.nudges < 3:
            for step in (.75,.45,.22,.10,.04):
                end = replace(start,x=start.x+step*cos(start.yaw),y=start.y+step*sin(start.yaw))
                leg = self._certify(snapshot,start,forward_ground_connection(start,end,self.cfg),
                                    'moving forward to observe',cancelled)
                if leg:
                    self.nudges += 1
                    return leg
        return LocalStep([], 'no observed route')

    def _return_to_observed(self,snapshot,start,cancelled):
        x,y = self.returning_to
        distance = hypot(x-start.x,y-start.y)
        if distance > .12:
            yaw = atan2(y-start.y,x-start.x)
            step = min(distance,self.horizon)
            end = replace(start,x=start.x+step*cos(yaw),y=start.y+step*sin(yaw),yaw=yaw)
            pieces = forward_ground_connection(start,end,self.cfg)
            leg = self._certify(snapshot,start,pieces,'returning to observed ground',cancelled)
            if leg:
                if abs(_wrap(yaw-start.yaw)) > pi/8:
                    return self._turn(snapshot,start,yaw,cancelled)
                return leg
        self.returning_to = None

    def _landing(self,snap,start,goal,barrier,cancelled):
        """Check sloping approaches to visible landing patches beyond the obstacle."""
        bx,by,dx,dy,_ = barrier
        world = snap.world()
        options = []
        # A fixed forward lens cannot see straight down from a hover. Look for
        # an observed landing patch *ahead*, also allowing a later ground leg.
        angles = [start.yaw + delta*pi/18 for delta in (0,-1,1,-2,2,-3,3)]
        target_bearing = atan2(goal[1]-start.y,goal[0]-start.x)
        if abs(_wrap(target_bearing-start.yaw)) < pi/6:
            angles.append(target_bearing)
        for angle in angles:
            for distance in (0.,.5,.9,1.3,1.7,2.1,2.5,3.,3.5,hypot(goal[0]-start.x,goal[1]-start.y)):
                if distance > 3.55:
                    continue
                x,y = start.x+distance*cos(angle),start.y+distance*sin(angle)
                if (x-bx)*dx+(y-by)*dy < .32:
                    continue
                handoff = replace(start,x=x,y=y,z=self.cfg.trigger_height,yaw=angle)
                if (collision_free(world,handoff,self.cfg) and
                        collision_free(world,replace(handoff,z=0.,mode='GROUND',alpha=FOLDED),self.cfg)):
                    score = hypot(goal[0]-x,goal[1]-y) + distance
                    options.append((score,handoff))
        for _, handoff in sorted(options,key=lambda item:item[0]):
            descent = _air_connector(start,ZERO,handoff,self.cfg)
            if descent is None:
                continue
            pieces = descent + _transfer(handoff,False,self.cfg)
            result = self._certify(snap,start,pieces,'landing in observed space',cancelled,smooth=True)
            if result:
                p = result.path[-1]
                result.path.append(replace(p,mode='GROUND',t=p.t+self.cfg.sample_dt))
                self.flight_barrier = None
                return result

    def _air(self, snap, start, goal, barrier, cancelled):
        """Use observed volume to gain a viewpoint, then reobserve before continuing."""
        x,y,dx,dy,top = barrier
        angle = atan2(dy,dx)
        on_ground = start.mode == 'GROUND'
        signed = (start.x-x)*dx + (start.y-y)*dy
        if not on_ground and signed > -.45:
            landed = self._landing(snap,start,goal,barrier,cancelled)
            if landed:
                return landed
        if abs(_wrap(start.yaw-angle)) > pi/6:
            if on_ground:
                if self._view_key(start,angle) in self.views:
                    return None
                return self._turn(snap,start,angle,cancelled)
            # Exploration from a new heading must be allowed to make progress
            # in that direction. A goal-aligned heading may lead into a tree.
            angle = start.yaw
            dx,dy = cos(angle),sin(angle)
            if dx*barrier[2]+dy*barrier[3] < -.15 and signed < .32:
                return None
        base = replace(start,z=self.cfg.trigger_height,alpha=OPEN,mode='AIR') if on_ground else start
        up = _transfer(start,True,self.cfg) if on_ground else []
        # Grow only inside depth-confirmed volume. The wall may occlude its
        # far-side ground until a new image is taken above its crest.
        ci,cj = self._cell(snap,x,y)
        window = snap.grid[max(0,ci-2):ci+3,max(0,cj-2):cj+3]
        occupied_z = np.flatnonzero((window==1).any(axis=(0,1)))
        if len(occupied_z):
            top = max(top,(occupied_z[-1]+1)*snap.resolution)
        clearance = top - GROUND_BASE_Z - _footprint(OPEN, angle)[0].zmin + .18
        # When the approach is short, an occluded climb above the camera can
        # strand the vehicle against the face. Keep exploring on tracks unless
        # the overhead volume at the departure actually reaches the crest.
        if on_ground and -signed < self.horizon:
            crest = replace(base,z=clearance)
            ahead = replace(crest,x=base.x+.18*dx,y=base.y+.18*dy)
            if not all(collision_free(snap.world(),p,self.cfg) for p in (crest,ahead)):
                return None
        height = min(snap.ceiling-.18, max(self.cfg.trigger_height,clearance,
                                            min(clearance+.15,base.z+.12)))
        air_search = _Search(snap.world(),self.cfg,dict(expanded=0,lattice_generated=0),cancelled)
        searched = False
        if not air_search.feasible(up):
            return None
        for horizontal in (self.horizon, .8, .5, .25, .12, 0.):
            distance = min(horizontal,hypot(goal[0]-start.x,goal[1]-start.y))
            for z in dict.fromkeys((height, min(height,base.z+.38),base.z)):
                end = replace(base,x=base.x+distance*dx,y=base.y+distance*dy,z=z,yaw=angle)
                if hypot(distance,z-base.z) < .08:
                    continue
                end_signed = (end.x-x)*barrier[2]+(end.y-y)*barrier[3]
                if (signed < 0 and end_signed > signed and
                        z < clearance - max(0.,-end_signed-.32)*.60 - .035):
                    continue  # maintain room to climb in the observed approach
                if not collision_free(snap.world(),end,self.cfg):
                    continue
                shot = _air_connector(base,ZERO,end,self.cfg)
                if not searched:
                    # Try the original velocity-labelled 3-D acceleration A*
                    # on the leading certified endpoint as well as the TABV shot.
                    searched = True
                    try:
                        lattice = air_search.segment(base,end,True,28)
                    except _BudgetExceeded:
                        lattice = None
                    if lattice:
                        path = sample_ground_pieces(base,lattice,self.cfg)
                        visible = all((b.x-a.x)*cos(a.yaw)+(b.y-a.y)*sin(a.yaw) >=
                                      .7*hypot(b.x-a.x,b.y-a.y)-1e-8 for a,b in zip(path,path[1:]))
                        if visible and (not shot or not air_search.feasible(shot) or
                                sum(_piece_cost(s,self.cfg) for s in lattice) <
                                sum(_piece_cost(s,self.cfg) for s in shot)):
                            shot = lattice
                if not shot:
                    continue
                leg = self._certify(snap,start,up+shot,'observed local flight',cancelled,smooth=True)
                if leg:
                    self.flight_barrier = barrier
                    return leg
        return None

    def _find_viewpoint(self,snap,start,goal,barrier):
        """Seek lateral climbing room when a wall fills the lens at close range."""
        bx,by,nx,ny,_ = barrier
        if hypot(bx-start.x,by-start.y) > 1.25:
            return None
        world = snap.world()
        candidates = []
        forward = atan2(ny,nx)
        for along in (1.2,1.8,2.4,3.0):
            for side in (1,-1):
                for back in (1.35,1.8,2.25):
                    x,y = bx-nx*back-ny*side*along, by-ny*back+nx*side*along
                    key = round(x/.6), round(y/.6)
                    if key in self.tried_viewpoints or hypot(x-start.x,y-start.y) < .8:
                        continue
                    candidate = replace(start,x=x,y=y,yaw=forward)
                    if not collision_free(world,candidate,self.cfg):
                        continue
                    air = replace(candidate,z=self.cfg.trigger_height,alpha=OPEN,mode='AIR')
                    known_climb = collision_free(world,air,self.cfg)
                    score = (not known_climb, hypot(x-start.x,y-start.y)+hypot(x-goal[0],y-goal[1]))
                    candidates.append((score,x,y,key))
        if candidates:
            _,x,y,key = min(candidates)
            self.tried_viewpoints.add(key)
            return (x,y,forward)

    def step(self, snapshot, current, goal, cancelled=None):
        """Choose one verified segment; call again with a fresh image after it stops."""
        if cancelled and cancelled():
            raise CancelledError()
        start = replace(current,t=0.)
        if start.mode == 'GROUND':
            if not self.breadcrumbs or hypot(start.x-self.breadcrumbs[-1][0],start.y-self.breadcrumbs[-1][1]) > .4:
                self.breadcrumbs.append((start.x,start.y))
            if self.returning_to is not None:
                escape = self._return_to_observed(snapshot,start,cancelled)
                if escape:
                    return escape
        else:
            self.breadcrumbs.clear()
            self.tried_returns.clear()
        if self.viewpoint is not None:
            if hypot(start.x-self.viewpoint[0],start.y-self.viewpoint[1]) < .16:
                self.viewpoint = None
            else:
                goal = self.viewpoint
        distance = hypot(goal[0]-start.x,goal[1]-start.y)
        bearing = atan2(goal[1]-start.y,goal[0]-start.x)
        self.views.add(self._view_key(start,start.yaw))
        if start.mode == 'GROUND' and distance <= .012:
            if abs(_wrap(goal[2]-start.yaw)) <= .009:
                return LocalStep([], 'arrived', True)
            return self._turn(snapshot,start,goal[2],cancelled) or LocalStep([], 'no observed route')
        if start.mode != 'GROUND':
            if self.flight_barrier is not None:
                flight = self._air(snapshot,start,goal,self.flight_barrier,cancelled)
                if flight:
                    return flight
            return self._scan(snapshot,start,bearing,cancelled)

        if distance < .18 and abs(_wrap(bearing-start.yaw)) > pi/8:
            turn = self._turn(snapshot,start,bearing,cancelled)
            if turn:
                return turn
        if distance <= self.horizon and abs(_wrap(bearing-start.yaw)) <= pi/8:
            end = Sample(goal[0],goal[1],0.,bearing,FOLDED,'GROUND',0.)
            direct = self._certify(snapshot,start,forward_ground_connection(start,end,self.cfg),
                                   'local forward track',cancelled)
            if direct:
                return self._refine_ground(snapshot,start,direct,cancelled)
        field, blocked = self._guide(snapshot,start,goal)
        if field is None:
            return LocalStep([], 'goal outside planning bounds')
        src = self._cell(snapshot,start.x,start.y)
        use_field = np.isfinite(field[src])
        def cost(x,y):
            i,j = self._cell(snapshot,x,y)
            if not (0<=i<field.shape[0] and 0<=j<field.shape[1]) or blocked[i,j]:
                return float('inf')
            if use_field:
                return field[i,j]
            return hypot(goal[0]-x,goal[1]-y)
        base_cost = cost(start.x,start.y)
        barrier = self._barrier(snapshot,start,goal)
        options = []
        angles = [bearing,start.yaw] + [bearing + k*pi/12 for k in range(-11,13)]
        for yaw in angles:
            for length in (self.horizon,.75,.40,.16):
                length = min(length,distance)
                x,y = start.x+length*cos(yaw),start.y+length*sin(yaw)
                score = cost(x,y)
                if score >= base_cost - .06:
                    continue
                key = (round(x/.4),round(y/.4))
                end = Sample(x,y,0.,_wrap(yaw),FOLDED,'GROUND',0.)
                # Heading and repeat penalties order local proposals only.
                priority = score + .22*abs(_wrap(yaw-start.yaw)) + .3*self.visits.get(key,0)
                options.append((priority,end,key))
        best_ground = None
        for _, end, key in sorted(options,key=lambda row: row[0]):
            if abs(_wrap(end.yaw-start.yaw)) > pi/8:
                # An unseen direction can be a viewing target but cannot be a
                # translation target until its depth image becomes available.
                if self._view_key(start,end.yaw) in self.views:
                    continue
                ground = self._turn(snapshot,start,end.yaw,cancelled)
            else:
                pieces = forward_ground_connection(start,end,self.cfg)
                ground = self._certify(snapshot,start,pieces,'local forward track',cancelled)
                if ground is None and all(collision_free(snapshot.world(),p,self.cfg)
                                          for p in sample_ground_pieces(start,pieces,self.cfg)):
                    # A grazing grid corner can invalidate an otherwise good
                    # viewing corridor. Offer nearby headings and shorter
                    # distances, with the same per-sample tracking allowance.
                    length = hypot(end.x-start.x,end.y-start.y)
                    for yaw_shift,scale in ((0.,.92),(-.035,1.),(.035,1.),(0.,.75)):
                        yaw = end.yaw+yaw_shift
                        alternate = replace(end,x=start.x+scale*length*cos(yaw),
                                            y=start.y+scale*length*sin(yaw),yaw=yaw)
                        ground = self._certify(snapshot,start,forward_ground_connection(start,alternate,self.cfg),
                                               'local forward track',cancelled)
                        if ground:
                            break
            if ground:
                best_ground = (ground,key)
                break
        # Prefer driving around nearby obstacles. A broad obstacle can justify
        # a flight when the measured ground options only run along its face.
        short_detour = use_field and field[src]-distance < self.horizon
        if self.viewpoint is None and barrier and (best_ground is None or (not short_detour and
                (best_ground[0].status == 'turning to observe' or
                 (barrier[0]-start.x)**2+(barrier[1]-start.y)**2 < 2.1**2))):
            air = self._air(snapshot,start,goal,barrier,cancelled)
            if air:
                return air
            self.viewpoint = self._find_viewpoint(snapshot,start,goal,barrier)
            if self.viewpoint is not None:
                return self.step(snapshot,start,goal,cancelled)
        if best_ground is not None:
            ground,key = best_ground
            if ground.status != 'turning to observe':
                self.visits[key] = self.visits.get(key,0)+1
                self.nudges = 0
                return self._refine_ground(snapshot,start,ground,cancelled)
            return ground
        return self._scan(snapshot,start,bearing,cancelled)

    def _refine_ground(self,snapshot,start,direct,cancelled):
        end = direct.path[-1]
        if hypot(end.x-start.x,end.y-start.y) < .12:
            return direct
        world = snapshot.world()
        search = _Search(world,self.cfg,dict(expanded=0,lattice_generated=0),cancelled)
        try:
            pieces = search.segment(start,replace(end,t=0.),False,24)
        except _BudgetExceeded:
            pieces = None
        result = direct
        if pieces:
            checked = self._certify(snapshot,start,pieces,direct.status,cancelled)
            if checked is not None:
                result = checked
        from .tabv_bspline import optimize_trajectory
        optimized = optimize_trajectory(result.path,world,self.cfg)
        if self._tracked_clear(world,optimized):
            result.path = optimized
        return result
