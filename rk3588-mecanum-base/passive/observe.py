#!/usr/bin/env python3
"""C26 parked viewer. Optional RX-only wheel telemetry and local key preview."""
import argparse
from contextlib import ExitStack
from collections import Counter
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

import yaml
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformListener, Buffer, TransformException
from visualization_msgs.msg import Marker, MarkerArray

from lidar_runtime import ROOT, start_lidar, thermal, on_stop, driver_stop
from proximity import evaluate, expired, outline, LEVELS, NEAR, WATCH
from decision import (DisplayGuard, inspect_scan, describe, unknown, ENGLISH,
                      SIDE_ENGLISH, DIRECTIONS, HALF_X, HALF_Y)

HERE = Path(__file__).resolve().parent
BASE = 'base_footprint'
SECTOR_EN = {'前':'FRONT','左前':'FRONT-LEFT','左':'LEFT','左后':'BACK-LEFT',
             '后':'BACK','右后':'BACK-RIGHT','右':'RIGHT','右前':'FRONT-RIGHT'}


def model(out):
    """Prepare a parked CAD copy. Preserve the original SolidWorks description."""
    cfg = yaml.safe_load((ROOT/'hardware/laser_extrinsics.yaml').read_text())
    mount = cfg['laser_from_base_link']
    x,y,z = map(float, mount['xyz_m'])
    roll,pitch,yaw = map(float, mount['rpy_rad'])
    base = float(cfg['base_link_height_m'])
    if not all(map(math.isfinite,(x,y,z,roll,pitch,yaw,base))) or roll or pitch:
        raise ValueError('仅支持水平安装的雷达')
    assets = Path(get_package_share_directory('ares_description')).resolve()
    robot = ET.parse(assets/'urdf/ares_description.urdf').getroot()
    for element in robot.findall('gazebo'):
        robot.remove(element)
    for joint in robot.findall('joint'):
        if joint.get('type') != 'fixed':
            if not joint.get('name','').startswith('wheel_'):
                raise ValueError('发现非车轮的活动关节')
            joint.set('type','fixed')
            for tag in ['axis','limit','dynamics','mimic']:
                for child in joint.findall(tag):
                    joint.remove(child)
    for mesh in robot.findall('.//mesh'):
        prefix = 'package://ares_description/'
        name = mesh.get('filename','')
        if not name.startswith(prefix):
            raise ValueError('非预期的 CAD 资源')
        resource = (assets/name[len(prefix):]).resolve(strict=True)
        if assets not in resource.parents:
            raise ValueError('CAD 文件越界')
        mesh.set('filename',resource.as_uri())
    laser = robot.find("joint[@name='lidar_joint']")
    if laser.find('parent').get('link') != 'base_link' or laser.find('child').get('link') != 'lidar_link':
        raise ValueError('需要核对雷达安装关节')
    laser.find('origin').attrib.update(xyz=f'{x} {y} {z}',rpy=f'0 0 {yaw}')
    for name in (BASE,'laser'):
        ET.SubElement(robot,'link',name=name)
    for parent,child,offset in [(BASE,'base_link',base),('lidar_link','laser',0.)]:
        joint = ET.SubElement(robot,'joint',name=parent+'_to_'+child,type='fixed')
        ET.SubElement(joint,'parent',link=parent)
        ET.SubElement(joint,'child',link=child)
        ET.SubElement(joint,'origin',xyz=f'0 0 {offset}',rpy='0 0 0')
    text=ET.tostring(robot,encoding='unicode')
    (out/'parked.urdf').write_text(text)
    params={'/c26_static_cad':{'ros__parameters':{'robot_description':text}}}
    (out/'model.yaml').write_text(yaml.safe_dump(params))
    return x,y,z+base,yaw


def component(stack, out, package, name, args):
    exe = Path(get_package_prefix(package))/'lib'/package/package
    log = stack.enter_context((out/(name+'.log')).open('w'))
    cmd=[str(exe),*args]
    if package == 'rviz2':
        cmd=['/usr/bin/nice','-n','7',*cmd]
    process = subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,
                               stdin=subprocess.DEVNULL,start_new_session=True)
    stack.callback(driver_stop,process)
    return process


def annotations(stamp, reading, decision=None, shadow=None):
    markers=[]
    def add(kind, rgb):
        m=Marker()
        m.header.frame_id=BASE
        m.header.stamp=stamp
        m.ns='c26_clearance'
        m.id=len(markers)
        m.type=kind
        m.action=Marker.ADD
        m.pose.orientation.w=1.
        m.color.r,m.color.g,m.color.b = rgb
        m.color.a=.95
        m.lifetime.nanosec=300000000
        markers.append(m)
        return m

    for delta, color in [(0.,(.66,.78,.91)),(NEAR,(1.,.28,.21)),(WATCH,(1.,.74,.17))]:
        m=add(Marker.LINE_STRIP,color)
        m.scale.x=.005
        m.points=[Point(x=x,y=y,z=.008) for x,y in outline(delta)]
    arrow=add(Marker.ARROW,(.82,1.,.88))
    arrow.scale.x,arrow.scale.y,arrow.scale.z=.014,.04,.035
    arrow.points=[Point(x=.115,y=0.,z=.31),Point(x=.225,y=0.,z=.31)]
    closest=reading['nearest'] if reading else None
    if closest:
        d=closest['gap_m']
        color=(1.,.27,.24) if d<=NEAR else ((1.,.75,.17) if d<=WATCH else (.77,.9,1.))
        marker=add(Marker.SPHERE,color)
        marker.pose.position=Point(x=closest['x_m'],y=closest['y_m'],z=.23)
        marker.scale.x=marker.scale.y=marker.scale.z=.035
    if closest and decision is None:
        x,y=closest['x_m'],closest['y_m']
        right=-1 if y<=0 else 1
        label=add(Marker.TEXT_VIEW_FACING,color)
        label.scale.z=.051
        label.text=f'{100*d:.1f}cm'
        label.pose.position=Point(x=x+.075,y=y+right*.325,z=.27)
        indicator=add(Marker.LINE_STRIP,color)
        indicator.scale.x=.003
        indicator.points=[Point(x=x,y=y,z=.23),Point(x=x+.075,y=y+right*.155,z=.27),
                          Point(x=x+.075,y=y+right*.19,z=.27)]
    if decision is not None:
        # Fixed IDs, including on loss of signal. No moving pose or velocity.
        if not closest:
            gone=add(Marker.SPHERE,(0.,0.,0.))
            gone.action=Marker.DELETE
        def panel(x,y,width,height):
            bg=add(Marker.CUBE,(.044,.088,.124))
            bg.pose.position=Point(x=x,y=y,z=.36)
            bg.scale.x,bg.scale.y,bg.scale.z=height,width,.002

        def text_at(x,y,label,color,size=.048):
            # This RViz renderer advances by a large world-space unit per space.
            # Place separate columns explicitly so words stay inside the viewport.
            m=add(Marker.TEXT_VIEW_FACING,color)
            m.text=label.replace(' ','-')
            m.pose.position=Point(x=x,y=y,z=.43)
            m.scale.z=size

        if shadow is not None:
            # The compass shows a single, consistent swept-body criterion.
            # It is deliberately separate from the older distance-only hints.
            pale=(.87,.94,1.)
            muted=(.75,.79,.86)
            red=(1.,.32,.26)
            green=(.33,.95,.77)
            amber=(1.,.78,.25)
            mask=shadow['mask']
            rx=shadow['rx']
            key=shadow['key']
            positions=((.58,0.),(.49,-.63),(0.,-.77),(-.49,-.63),
                       (-.58,0.),(-.49,.63),(0.,.77),(.49,.63))
            for i,(tag,(x,y)) in enumerate(zip(
                    ('FWD','F-R','RIGHT','B-R','BACK','B-L','LEFT','F-L'),positions)):
                hit=mask is not None and not mask & (1 << i)
                label='?' if mask is None else ('BLOCK' if hit else 'OPEN')
                tint=muted if mask is None else (red if hit else green)
                panel(x,y,.47,.105)
                text_at(x,y,tag+':'+label,tint,.043)
            # Stable ID for the selected direction. The arrow is a display marker.
            request=add(Marker.ARROW,amber)
            if key is not None and key<8:
                a=-key*math.pi/4
                request.scale.x,request.scale.y,request.scale.z=.019,.053,.05
                request.points=[Point(x=r*math.cos(a),y=r*math.sin(a),z=.34) for r in (.18,.38)]
            else:
                request.action=Marker.DELETE
            panel(.875,0.,1.95,.13)
            panel(-.85,0.,1.95,.16)
            if shadow.get('virtual_pad'):
                text_at(.875,.665,'N10P',pale,.046)
                text_at(.875,0.,'SIM-PAD',amber,.048)
                text_at(.875,-.665,'UART-OFF',green,.046)
            else:
                text_at(.875,.665,'RX-ONLY',pale,.046)
                lock=rx['state'] if rx else 'NO-RX'
                text_at(.875,0.,lock,green if lock=='LOCKED' else amber,.048)
                battery=str(rx['battery'])+'%' if rx and rx['battery'] is not None else '--'
                text_at(.875,-.665,'BAT:'+battery,pale,.046)
            if shadow['keyboard']:
                from direction_permit.geometry import LABELS
                label='KEY:'+(LABELS[key] if key is not None else 'NONE')+'-'+shadow['result']
                color=red if shadow['result']=='BLOCK' else amber
            else:
                label='PREVIEW-ONLY' if mask is not None else 'SCAN:'+shadow['result']
                color=pale if mask is not None else amber
            text_at(-.813,0.,label,color,.045)
            if shadow.get('virtual_pad'):
                for y,hint in zip((.62,0.,-.62),('WASD','QEZC','SPACE=RESET')):
                    text_at(-.884,y,hint,pale,.039)
            else:
                values=rx['velocity'] if rx else ('--','--','--')
                for y,tag,v in zip((.62,0.,-.62),('VX','VY','WZ'),values):
                    text_at(-.884,y,tag+':'+str(v),pale,.043)
            return MarkerArray(markers=markers)

        colors={'near':(1.,.3,.23),'watch':(1.,.74,.15),
                'outside':(.46,.86,.97),'unknown':(.72,.72,.76)}
        for i,(key,tag) in enumerate(zip(DIRECTIONS,('FWD','BACK','LEFT','RIGHT'))):
            level=decision['status'][key]
            dx,dy=((1,0),(-1,0),(0,1),(0,-1))[i]
            region=add(Marker.CUBE,colors[level])
            region.color.a=.22 if level in ('near','watch') else .065
            region.scale.x=WATCH if dx else 2*HALF_X
            region.scale.y=WATCH if dy else 2*HALF_Y
            region.scale.z=.002
            region.pose.position=Point(x=dx*(HALF_X+WATCH/2),y=dy*(HALF_Y+WATCH/2),z=.004)
            panel(dx*.581,dy*.77,.48,.094)
            text_at(dx*.581,dy*.77,tag+':'+ENGLISH[level],colors[level])
        pale=(.91,.94,.99)
        panel(.876,0.,1.92,.121)
        panel(-.86,0.,1.92,.121)
        text_at(.876,.51,'PREVIEW-ONLY',pale,.052)
        text_at(.876,-.43,'SIDE-CHECK:'+SIDE_ENGLISH[decision['side']],pale,.052)
        if closest:
            text_at(-.86,.596,'LASER:%.1fcm' % (100*closest['range_m']),pale,.05)
            text_at(-.86,-.57,'BODY-GAP:%.1fcm' % (100*closest['gap_m']),pale,.05)
            text_at(-.86,0.,SECTOR_EN[closest['sector']],color,.046)
        else:
            text_at(-.86,0.,'SCAN-UNKNOWN',colors['unknown'],.051)
            for _ in range(2):
                add(Marker.TEXT_VIEW_FACING,pale).action=Marker.DELETE
    return MarkerArray(markers=markers)


def tf_pose(buffer,msg,expected):
    tf=buffer.lookup_transform(BASE,'laser',Time.from_msg(msg.header.stamp)).transform
    p,q=tf.translation,tf.rotation
    yaw=math.atan2(2*(q.w*q.z + q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if abs(q.x)+abs(q.y)>.00001 or any(abs(a-b)>.00001 for a,b in zip((p.x,p.y,p.z,yaw),expected)):
        raise RuntimeError('实际 TF 与安装配置不符')
    return p.x,p.y,yaw


def process(opt, out, result):
    with ExitStack() as stack:
        thermal()
        rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        node=rclpy.create_node('c26_ranges_viewer',enable_rosout=False)
        stack.callback(node.destroy_node)
        tfbuf=Buffer()
        listener=TransformListener(tfbuf,node)
        stack.callback(listener.unregister)
        marker_pub=node.create_publisher(MarkerArray,'/c26_display/ranges',1)
        expected=model(out)
        result['laser_xyz_yaw']=list(expected)
        print('雷达相对地面坐标系 x y z (m) 和偏航角 (rad)',expected,flush=True)
        times=[]
        stamps=[]
        valid=[]
        former=[]
        ages=[]
        cell_counts=[]
        flags=Counter()
        received=set()
        history=stack.enter_context((out/'ranges.jsonl').open('w',encoding='utf8'))
        state={'last':None,'last_t':None,'no_tf':0,'expired':0,'last_stamp':None,'stale':False,
               'next_unknown':0., 'decisions':Counter()}
        guard=DisplayGuard() if opt.decision else None
        shadow=None
        if opt.shadow:
            from shadow import Shadow, describe as shadow_text
            shadow=Shadow(opt.keys, virtual_pad=opt.virtual_pad, parked=opt.parked_check)

        box = None
        if opt.parked_check:
            from box_review import BoxReview, coverage_details, gap_text
            if getattr(opt, 'box_check', None):
                box = BoxReview(opt.box_check, getattr(opt, 'wait_aligned', False))
                # Shadow.finish runs first on exit and supplies the locked run verdict.
                stack.callback(box.finish, result)
                print(f'雷达{box.label}方目标距离 {box.target*100:.0f} cm。保持急停锁定。', flush=True)
                if box.wait_aligned:
                    print('最多等 20 秒对准箱面。只调整纸箱，摆好后退开，听从终端计时提示。', flush=True)
            scans_log = stack.enter_context((out/'scan_samples.jsonl').open('x', encoding='utf8'))
            result['coverage_failures'] = 0

        def lose_scan(reason):
            now=time.monotonic()
            if shadow:
                shadow.gate.invalidate('scan_lost')
                if shadow.parked:
                    shadow.parked.review.lose('scan_lost')
                    shadow.parked.problems.add('测距或坐标变换中断')
            if not state['stale']:
                state['stale']=True
                result['outages']+=1
                state['last']=None
                if guard:
                    guard.reset()
                    history.write(json.dumps(dict(event='unknown',reason=reason,
                        decision=unknown(reason)),ensure_ascii=False)+'\n')
                print(reason+'，距离和方向判断已失效。',flush=True)
                state['next_unknown']=0.
            if now>=state['next_unknown']:
                d=unknown(reason) if guard else None
                marker_pub.publish(annotations(node.get_clock().now().to_msg(),None,d,
                                                 shadow.snapshot(now) if shadow else None))
                state['next_unknown']=now+.12

        def accept(msg):
            now=time.monotonic()
            if shadow:
                shadow.poll(now)
            stamp=Time.from_msg(msg.header.stamp)
            age=(node.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
            if expired(age) or (state['last_stamp'] is not None and stamp.nanoseconds<=state['last_stamp']):
                state['expired']+=1
                if guard:
                    lose_scan('时间戳过期或重复')
                return
            try:
                mount=tf_pose(tfbuf,msg,expected)
            except TransformException:
                state['no_tf']+=1
                if guard:
                    lose_scan('雷达坐标变换缺失')
                return
            if times and (expired(now-times[-1]) or (guard and guard.stale(now))) and not state['stale']:
                lose_scan('扫描间断')
            reading=inspect_scan(msg,mount) if guard else evaluate(msg,mount)
            if guard:
                d=guard.update(reading,now,age)
                reading['decision']=d
                state['decisions'][d['status']['前']]+=1
            if shadow:
                reading['shadow']=shadow.scan(msg,mount,stamp.nanoseconds,now,age,
                        node.count_publishers('/scan') if opt.parked_check else 1)
            if opt.parked_check:
                check = reading['shadow']['parked']
                if check['reason'] == 'coverage':
                    detail = coverage_details(msg, mount)
                    reading['coverage_detail'] = detail
                    result['coverage_failures'] += 1
                    if not result.get('first_coverage') or len(times) > 0 and result['first_coverage']['scan'] == 1:
                        result['first_coverage'] = dict(scan=len(times)+1, **detail)
                        print(f'第 {len(times)+1} 圈覆盖不足，'+gap_text(detail), flush=True)
                if box:
                    reading['box'] = box.observe(msg, mount, stamp.nanoseconds, check,
                                                 shadow.parked.started is not None,
                                                 now=now, mask=reading['shadow']['mask'])
                # Retain every target sweep, plus anomalous sweeps in normal parked mode.
                if box or check['reason'] == 'coverage':
                    sample = dict(scan=len(times)+1, stamp_ns=stamp.nanoseconds, reason=check['reason'],
                                  angle_min=msg.angle_min, angle_increment=msg.angle_increment,
                                  range_min=msg.range_min, range_max=msg.range_max,
                                  ranges=[float(r) if math.isfinite(r) else None for r in msg.ranges])
                    scans_log.write(json.dumps(sample, separators=(',', ':'))+'\n')
            state.update(last=reading,last_t=now,last_stamp=stamp.nanoseconds,stale=False)
            times.append(now)
            stamps.append(stamp.nanoseconds)
            valid.append(reading['valid'])
            former.append(reading['former_mask'])
            cell_counts.append(reading['coverage_cells'])
            ages.append(age)
            for i,d in enumerate(msg.ranges):
                if math.isfinite(d) and msg.range_min<=d<=msg.range_max:
                    received.add(int(math.degrees(msg.angle_min+i*msg.angle_increment)%360)%360)
            status='unknown' if not reading['nearest'] else reading['levels'][reading['nearest']['sector']]
            flags[status]+=1
            history.write(json.dumps(dict(stamp_ns=stamp.nanoseconds,**reading),ensure_ascii=False)+'\n')
            marker_pub.publish(annotations(msg.header.stamp,reading,reading.get('decision'),
                                           reading.get('shadow')))
            if len(times)==1 or len(times)%10==0:
                state['sample']=dict(stamp_ns=stamp.nanoseconds,angle_min=msg.angle_min,angle_increment=msg.angle_increment,
                    ranges=[round(d,4) if math.isfinite(d) else None for d in msg.ranges],report=reading)
        node.create_subscription(LaserScan,'/scan',accept,qos_profile_sensor_data)
        cad=component(stack,out,'robot_state_publisher','cad',
            ['--ros-args','-r','__node:=c26_static_cad','--params-file',str(out/'model.yaml')])
        window=None
        if opt.view:
            window=component(stack,out,'rviz2','rviz',
                 ['-d',str(HERE/'observe.rviz'),'--ros-args','-r','__node:=c26_static_view'])
            (out/'rviz.pid').write_text(str(window.pid))
        # Bring up CAD and the display before collecting real scans. Keep
        # monitoring temperature while meshes load. No scan is discarded here.
        warmup=next_temp=time.monotonic()
        ready_since=None
        print('等待车体模型和固定坐标就绪…',flush=True)
        while True:
            now=time.monotonic()
            if now>=next_temp:
                c,fan=thermal()
                result['temperatures_c'].append(c)
                next_temp=now+.8
            if cad.poll() is not None or (window and window.poll() is not None):
                raise RuntimeError('模型或 RViz 未启动成功，详见日志')
            if node.count_publishers('/scan') or node.count_publishers('/cmd_vel') or node.count_subscribers('/cmd_vel'):
                raise RuntimeError('本地域已被占用，结束本轮检查')
            if now-warmup>14:
                raise RuntimeError('模型或显示准备超时，请核对 CAD 和图形环境')
            rclpy.spin_once(node,timeout_sec=.05)
            if tfbuf.can_transform(BASE,'laser',Time()) and (not window or marker_pub.get_subscription_count()):
                ready_since=ready_since or time.monotonic()
                if not window or time.monotonic()-ready_since>=1.3:
                    break
        result['startup_s']=round(time.monotonic()-warmup,2)
        driver=start_lidar(stack,out)
        if shadow:
            shadow.start(stack,result,out)
        begin=next_check=time.monotonic()
        result['viewer_requested']=bool(window)
        result['viewer_subscribed']=False
        print('静态观察。净距从带 15 mm 余量的车体轮廓量起。红线 15 cm，黄线 30 cm。',flush=True)
        if guard and not shadow:
            print('仅预览，不控制车辆。四个方向按车体平移范围检查，侧向复核只表示候选。',flush=True)
        parked = shadow.parked if shadow else None
        def timed_from():
            return box.started if box and box.wait_aligned else parked.started

        if parked:
            result.update(completed=False, requested_s=opt.seconds)
            # Finish writing the current pair of scan/feedback records before
            # unwinding the observer. Do not convert Ctrl+C into a scan failure.
            def interrupt(*_):
                result['error'] = '用户中断，采样未完成'
                result['interrupted'] = True
            previous = signal.signal(signal.SIGINT, interrupt)
            stack.callback(signal.signal, signal.SIGINT, previous)
        while True:
            now = time.monotonic()
            if parked:
                if result.get('interrupted'):
                    break
                start = timed_from()
                if box and box.wait_aligned and start is None and parked.started is not None:
                    if parked.problems:
                        result['error'] = '准备期间静止或扫描检查异常，已结束本轮'
                        break
                    if now-parked.started >= 20.:
                        result['error'] = '准备超时，未在 20 秒内对准并稳定，未开始正式计时'
                        break
                if start is not None and now-start >= opt.seconds:
                    result['completed'] = True
                    break
                if parked.started is None and now-begin > 6:
                    result['error'] = '启动六秒内未获得连续三圈有效扫描'
                    break
            elif now-begin >= opt.seconds:
                break
            if driver.poll() is not None or cad.poll() is not None:
                raise RuntimeError('雷达或模型进程提前退出，请查阅日志')
            if window and window.poll() is not None:
                if parked:
                    result['error'] = 'RViz 提前关闭，采样未完成'
                print('RViz 已关闭，结束本次观察。')
                break
            rclpy.spin_once(node,timeout_sec=.045)
            now=time.monotonic()
            if shadow:
                shadow.poll(now)
                view=shadow.snapshot(now)
                ident=(view['result'],view['key'],view['rx'] and view['rx']['state'])
                if ident != shadow.last_print:
                    print('  '+shadow_text(view),flush=True)
                    shadow.last_print=ident
                if shadow.gate.reason=='timeout' and not state['stale']:
                    lose_scan('雷达数据超过 240 ms')
            if times and (expired(now-times[-1]) or (guard and guard.stale(now))):
                lose_scan('扫描间断')
            if now>=next_check:
                next_check=now+1
                c,fan=thermal()
                result['temperatures_c'].append(c)
                result['fan']=fan
                count=node.count_publishers('/scan')
                if count>1:
                    raise RuntimeError('存在多个扫描发布者，请先检查来源')
                if window and marker_pub.get_subscription_count()>0 and node.count_subscribers('/scan')>1:
                    result['viewer_subscribed']=True
                if node.count_publishers('/cmd_vel') or node.count_subscribers('/cmd_vel'):
                    raise RuntimeError('当前域有速度端点，结束观察')
                elapsed = f'{now-begin:4.1f}s'
                if parked:
                    start = timed_from()
                    if parked.started is None:
                        elapsed = '预热'
                    elif start is None:
                        elapsed = f'对准 {now-parked.started:4.1f}/20s'
                    else:
                        elapsed = f'{now-start:4.1f}/{opt.seconds}s'
                prefix=f'{elapsed}  {c:.1f} °C  {len(times)} 圈'
                r=state['last']
                if not r or state['stale'] or not r['nearest']:
                    print(prefix,'  测距未知，等待 /scan 和 TF',flush=True)
                else:
                    near=r['nearest']
                    values='  '.join(f'{name}{r["gaps_m"][name]*100:.0f}' if level!='unknown' else name+'?' for name,level in r['levels'].items())
                    print(f'{prefix}  净距(cm)  {values}   最近 {near["sector"]} {near["gap_m"]*100:.1f} cm  {LEVELS[r["levels"][near["sector"]]]}',flush=True)
                    if box:
                        print('  '+box.describe(r['box']), flush=True)
                    if shadow:
                        print('  '+shadow_text(view),flush=True)
                    elif guard:
                        print(f'  雷达 {100*near["range_m"]:.1f} cm，车体净距 {100*near["gap_m"]:.1f} cm  '+describe(r['decision']),flush=True)
                if now-begin>6 and not times:
                    raise RuntimeError('未收到可用扫描和 TF，请核对电源、网口及日志')
        if parked:
            start = timed_from()
            result['timed_s'] = round(time.monotonic()-start, 3) if start is not None else 0.
            if box and box.wait_aligned and parked.started is not None:
                end = start if start is not None else time.monotonic()
                result['alignment_s'] = round(end-parked.started, 3)
        hz=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0.
        result.update(n=len(times),hz=round(hz,3),angles_seen=len(received),sources=node.count_publishers('/scan'),
                      last=state['last'],no_tf=state['no_tf'],expired=state['expired'],levels=dict(flags),
                      max_gap_s=round(max((b-a for a,b in zip(times,times[1:])),default=0.),4),
                      max_scan_interval_s=round(max(((b-a)*1e-9 for a,b in zip(stamps,stamps[1:])),default=0.),4),
                      max_msg_age_s=round(max(ages,default=0.),4),min_angular_cells=min(cell_counts,default=0),
                      old_sector_min=min(former,default=0),old_sector_median=statistics.median(former) if former else 0,
                      median_valid=statistics.median(valid) if valid else 0,elapsed_s=round(time.monotonic()-begin,3))
        if state.get('sample'):
            (out/'example_scan.json').write_text(json.dumps(state['sample'],ensure_ascii=False))
        if guard:
            result['forward_counts']=dict(state['decisions'])
            result['decision_ready']=bool(state['last'] and not state['stale'] and
                                          not state['last']['decision']['reason'])
        ok=bool(len(times)>10 and 8<hz<12 and result['sources']==1 and not expired(time.monotonic()-times[-1])
                and result['angles_seen']>=350 and result['old_sector_median']>=80
                and result['outages']==0 and result['max_gap_s']<=.3 and result['expired']==0
                and result['max_scan_interval_s']<=.3 and result['no_tf']==0
                and (not guard or result['decision_ready'])
                and (not opt.view or result['viewer_subscribed']))
        complete = result.get('completed', True)
        result['check_ok']=ok and complete
        verdict = '未完成' if not complete else ('通过' if ok else '待复核')
        print('全周扫描和 TF 核对', verdict,f'{hz:.2f} Hz，原裁剪区每圈中位数 {result["old_sector_median"]} 点。',flush=True)
        return 0 if ok else 2


def main():
    ap=argparse.ArgumentParser(description='N10P 与静止 C26 车体模型的只读近距显示')
    ap.add_argument('--seconds',type=int,metavar='5..120',choices=range(5,121))
    ap.add_argument('--view',action='store_true',help='在当前图形桌面打开 RViz')
    ap.add_argument('--decision',action='store_true',help='显示静态方向判断和侧向候选，无控制输出')
    ap.add_argument('--shadow',action='store_true',help='只读 STM32 轮速并显示雷达八向判断，绝不下发控制')
    ap.add_argument('--keys',action='store_true',help='仅在终端模拟方向选择，自动开启 --shadow')
    ap.add_argument('--virtual-pad',action='store_true',help='真实 N10P 与终端模拟手柄，完全不打开底盘串口')
    ap.add_argument('--parked-check',action='store_true',
                    help='原固件静止核对，须急停锁定。只读轮速、电池和雷达，六组低速几何检查')
    ap.add_argument('--box-check', choices=('front','right'),
                    help='单方向静止核对，先摆好箱子再启动。正前 25 cm，正右 30 cm。默认 8 秒')
    ap.add_argument('--wait-aligned', action='store_true',
                    help='仅配合 --box-check 使用。最多等 20 秒对准纸箱，随后连续计时一次')
    opt=ap.parse_args()
    if opt.wait_aligned and not opt.box_check:
        ap.error('--wait-aligned 需要指定 --box-check front 或 right')
    if opt.seconds is None:
        opt.seconds = 8 if opt.box_check else 15
    if opt.box_check:
        opt.parked_check = True
    if opt.parked_check and (opt.keys or opt.virtual_pad):
        ap.error('--parked-check 请保持车辆静止，不能与模拟手柄同时使用')
    if opt.virtual_pad and (opt.shadow or opt.keys):
        ap.error('--virtual-pad 不使用串口，请单独使用，不要同时指定 --shadow 或 --keys')
    opt.shadow=opt.shadow or opt.keys or opt.virtual_pad or opt.parked_check
    opt.decision=opt.decision or opt.shadow
    if os.getenv('ROS_DOMAIN_ID')!='96' or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST':
        ap.error('请用 bash passive/observe.sh 启动')
    if opt.view and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        ap.error('请在 NoMachine 图形桌面运行 --view，或省略该参数只看终端')
    for sig in (signal.SIGHUP,signal.SIGTERM,signal.SIGINT):
        signal.signal(sig,on_stop)
    out=ROOT/'.run'/('observe_'+time.strftime('%Y%m%d_%H%M%S')+f'_{os.getpid()}')
    out.mkdir()
    os.environ['ROS_LOG_DIR']=str(out)
    print('记录目录',out,flush=True)
    result=dict(temperatures_c=[],outages=0,check_ok=False,uart_opened=False,
                mode='stationary_decision_preview' if opt.decision else 'stationary_display_only',
                mount_height_estimated=True,motion_output=False)
    try:
        code=process(opt,out,result)
        if result.get('interrupted'):
            return 130
        if opt.box_check and not result.get('box_ok'):
            return 2
        if opt.parked_check:
            return code if result.get('parked_ok') else 2
        if opt.virtual_pad:
            return code if result.get('preview_ok') else 2
        if opt.shadow and not result.get('joint_ok'):
            return 2
        return code
    except KeyboardInterrupt:
        result.update(error='用户中断，采样未完成', interrupted=True, completed=False)
        if opt.parked_check:
            result['parked_ok']=False
            if opt.box_check:
                result['box_ok']=False
        print(result['error'],file=sys.stderr)
        return 130
    except (OSError,RuntimeError,ValueError) as exc:
        result['error']=str(exc) or type(exc).__name__
        if opt.parked_check:
            result['parked_ok']=False
            if opt.box_check:
                result['box_ok']=False
        print(result['error'],file=sys.stderr)
        return 1
    finally:
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf8')


if __name__=='__main__':
    sys.exit(main())
