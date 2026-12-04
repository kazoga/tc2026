"""路面の欠測・溝・障害物を最終回復の支持領域から除く。"""
import numpy as np
import pytest
from lidar_layer_slicer.ground_core import GroundSupport


def plane():
    x,y=np.meshgrid(np.arange(-1.5,7,.05),np.arange(-3,3,.05))
    return np.column_stack((x.ravel(),y.ravel(),np.full(x.size,-.15),np.full(x.size,10.)))


def cell(data,core,x,y):
    return data[int((y-core.config.ymin)/.15),int((x-core.config.xmin)/.15)]


def test_flat_observed_pavement_supports_robot_but_not_outside():
    core=GroundSupport();data,_,_=core.update(plane(),(0,0,0),np.eye(3),1.)
    assert cell(data,core,2,0)==0
    assert cell(data,core,10,0)!=0
    assert cell(data,core,2,3.1)!=0


@pytest.mark.parametrize('hazard',['rut','material','obstacle','missing'])
def test_footprint_rejects_rut_grass_like_material_obstacle_and_unknown(hazard):
    core=GroundSupport();points=plane();area=(abs(points[:,0]-2)<.2)&(abs(points[:,1])<.3)
    if hazard=='rut':points[area,2]-=.10
    elif hazard=='material':points[area,3]=150
    elif hazard=='obstacle':points[area,2]+=.3
    else:points=points[~area]
    data,_,_=core.update(points,(0,0,0),np.eye(3),1.)
    assert cell(data,core,2,0)!=0


def test_position_jump_discards_previous_ground_evidence():
    core=GroundSupport();core.update(plane(),(0,0,0),np.eye(3),1.)
    data,_,_=core.update(np.empty((0,4)),(5,0,0),np.eye(3),1.1)
    assert not (data==0).any()


def test_repeated_sparse_hits_do_not_fill_missing_ground():
    core=GroundSupport();points=plane()[::20]
    first,_,_=core.update(points,(0,0,0),np.eye(3),1.)
    for i in range(1,6):last,_,_=core.update(points,(0,0,0),np.eye(3),1.+i*.2)
    assert np.array_equal(first,last)
