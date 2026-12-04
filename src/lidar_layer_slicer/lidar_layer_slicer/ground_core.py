"""短時間の実測路面を最終回復の路面支持グリッドへ変換する。"""
from collections import deque
import math
import numpy as np
from route_survey.free_space_core import SpaceConfig, build_space, GROUND


class GroundSupport:
    def __init__(self, radius=.55, window=6.):
        self.config = SpaceConfig(xmin=-3.,xmax=16.,ymin=-8.,ymax=8.,radius=radius)
        self.window = window
        self.frames = deque()
        self.last = None

    def update(self, points_base, position, rotation, stamp):
        """同時刻の自己位置で世界座標へ蓄積。位置跳躍と時刻逆行では破棄する。"""
        position = np.asarray(position)
        if self.last is not None:
            old_stamp, old_pos = self.last
            dt=stamp-old_stamp
            if dt <= 0 or dt > 1. or np.linalg.norm(position-old_pos) > 2*dt+.15:
                self.frames.clear()
        self.last=(stamp,position.copy())
        points=np.asarray(points_base,dtype=float).copy()
        if points.ndim != 2 or points.shape[1] != 4:
            raise ValueError('XYZI required')
        points=points[np.isfinite(points).all(axis=1)]
        world=points.copy();world[:,:3]=points[:,:3]@rotation.T+position
        self.frames.append((stamp,world))
        while self.frames and (stamp-self.frames[0][0]>self.window or len(self.frames)>60):
            self.frames.popleft()
        yaw=math.atan2(rotation[1,0],rotation[0,0])
        c,s=math.cos(yaw),math.sin(yaw)
        level=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
        accumulated=np.concatenate([p for _,p in self.frames])
        accumulated[:,:3]=(accumulated[:,:3]-position)@level
        mask=(abs(accumulated[:,0])<17)&(abs(accumulated[:,1])<9)&(abs(accumulated[:,2])<2)
        accumulated=accumulated[mask]
        # 同じ点を繰り返し数えて支持点数を増やさない。
        voxel=np.floor((accumulated[:,:3]+[17.,9.,2.])/.025).astype(np.int64)
        key=(voxel[:,0]*1024+voxel[:,1])*256+voxel[:,2]
        _,indices=np.unique(key,return_index=True)
        accumulated=accumulated[indices]
        current=world.copy();current[:,:3]=(current[:,:3]-position)@level
        space=build_space(accumulated,np.empty((0,2)),self.config)
        if space.plane is not None:
            residual=current[:,2]-(current[:,:2]@np.asarray(space.plane[:2])+space.plane[2])
            obstacles=current[(residual>.065)&(residual<1.5),:2]
            if len(obstacles):
                space=build_space(accumulated,obstacles,self.config)
        # 車体半径による縮小は受信側で行い、送受信側の半径設定の不一致を避ける。
        data=np.where(space.labels==GROUND,0,100).astype(np.int8)
        data[space.labels==0]=-1
        return data,(float(position[0]),float(position[1]),yaw),space.reason
