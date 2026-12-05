#!/usr/bin/env python3
"""同じ人工路面と失敗履歴でFastモデルの応答時間・経路成立を比較する。実機性能ではない。"""
import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import statistics
import time
import numpy as np
import cv2
from avoidance_advisor.cli_core import CliConfig, CliRunner
from avoidance_advisor.recovery_core import (recovery_cli_config, recovery_schema, build_recovery_prompt,
                                             parse_recovery, RECOVERY_INSTRUCTIONS)
from route_follower.recovery_core import GroundGrid, RecoveryScan, validate_plan, scan_path_clear


def fixture(kind):
    width,height,res=36,24,.25
    cells=[]
    for row in range(height):
        for col in range(width):
            x,y=-1+(col+.5)*res,-3+(row+.5)*res
            free=(-.6<x<6.8 and abs(y)<1.8 and not (1.0<x<3.0 and abs(y)<1.0))
            if kind == 'rut':
                free=free and x<1.0
            if kind == 'failed_left':
                free=free and not (1<x<4 and y>0)
            cells.append(0 if free else 100)
    ground=GroundGrid((-1,-3,0),res,width,height,tuple(cells))
    runs=[]
    for row in range(height):
        begin=None
        for col in range(width+1):
            free=col<width and cells[row*width+col]==0
            if free and begin is None:begin=col
            if not free and begin is not None:runs.append([row,begin,col-1]);begin=None
    context={'frame':'request_base_link','origin_map':[0,0,0],'route_version':1,'waypoint_index':0,
             'terrain_precheck':False,'return_on_obstacle_stop':True,
             'max_distance_m':8.,'robot_radius_m':.45,'failure_count':3,'allow_outside_corridor':True,
             'corridor':[{'x':-1,'y':0,'left':.4,'right':.4},{'x':5,'y':0,'left':.4,'right':.4}],
             'rejoin_candidates':[{'index':0,'label':'resume','x':5,'y':0,'stop':False}],
             'ground_support':{'resolution':res,'origin':[-1,-3,0],'width':width,'height':height,'free_runs':runs},
             'failed_attempts':[{'kind':'local','reason':'blocked','points_local':[[0,.4],[2,.4]]}],
             'obstacles_local':[{'center':[2,0],'radius':.4}],
             'scan_rays_angle_range':[], 'scan_origin_map':[0,0,0],'scan_offset_x_m':.075}
    if kind=='failed_left':
        context['failed_attempts'].append({'kind':'recovery','reason':'left passage blocked',
                                           'points_local':[[.3,1.5],[3.3,1.5],[5,0]]})
    ranges=[]
    for i in range(721):
        angle=-math.pi+i*math.pi/360
        cx,cy=2-.075,0.
        projection=cx*math.cos(angle)+cy*math.sin(angle)
        disc=.4**2-(cx*cx+cy*cy-projection*projection)
        distance=projection-math.sqrt(disc) if disc>=0 and projection>0 else 10.
        ranges.append(distance)
        if i%4==0:context['scan_rays_angle_range'].append([round(angle,4),round(distance,3)])
    scan=RecoveryScan((0,0,0),tuple(ranges),-math.pi,math.pi/360,.05,10.)
    img=np.full((height*20,width*20,3),235,np.uint8)
    for row in range(height):
        for col in range(width):
            if cells[row*width+col] != 0:
                cv2.rectangle(img,(col*20,(height-1-row)*20),((col+1)*20-1,(height-row)*20-1),(60,60,60),-1)
    cv2.putText(img,'Ground evidence (light = observed support)',(8,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,0,255),1)
    ok,png=cv2.imencode('.png',img)
    return context,ground,scan,png.tobytes()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);parser.add_argument('--models',nargs='+',default=['gpt-6.1-sol','gpt-6.1-terra']);parser.add_argument('--effort',default='medium');args=parser.parse_args()
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    records=[]
    for model in args.models:
        for kind in ('within_blocked','rut','failed_left'):
            context,ground,scan,png=fixture(kind)
            command=recovery_cli_config(CliConfig(workspace_root=out/'invocations'),model,args.effort,28.)
            runner=CliRunner(command)
            invocation=runner.start(build_recovery_prompt(json.dumps(context),[]),files={
                'layers.png':png,'advice_schema.json':json.dumps(recovery_schema()).encode(),
                'classification_instructions.txt':RECOVERY_INSTRUCTIONS.encode()})
            invocation.wait(35.)
            result=invocation.result
            advice,reason=parse_recovery(result.stdout)
            payload=json.loads(advice.recovery_plan_json) if advice else None
            points,error=validate_plan(payload,context) if payload else (None,reason)
            success=bool(points and not error)
            ground_supported=bool(points and ground.path_supported([(0,0)]+points))
            first_segment_clear=bool(points and scan_path_clear([(0,0),points[0]],scan,context['robot_radius_m']))
            record={'model':model,'effort':args.effort,'case':kind,'status':result.status,
                    'elapsed_sec':round(result.elapsed_s,3),'passed':success,'validation':error,
                    'ground_supported_reference':ground_supported,'scan_clear_reference':first_segment_clear,
                    'proposal':payload,'workspace':str(invocation.workspace)}
            records.append(record);print(json.dumps(record,ensure_ascii=False),flush=True)
            (invocation.workspace/'stdout.txt').write_text(result.stdout)
            (invocation.workspace/'stderr.txt').write_text(result.stderr)
            (out/'results.json').write_text(json.dumps(records,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
