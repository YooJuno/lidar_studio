#!/usr/bin/env python3
"""Private Xvfb: sensor-time IDs, occlusion, seek/reset and cached UI actions.

The protocol fixture supplies known measurements to test integration with the
native tracker. It does not replace or evaluate the production neural models.
"""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import tempfile
import time
import traceback
from ui_gl_smoke import X11, capture, changed_pixels, settings_inventory
from ui_controls import Controls


def write_fixture(folder):
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import PointCloud2, PointField
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(folder),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(id=0,name='/b2/points',type='sensor_msgs/msg/PointCloud2',serialization_format='cdr'))
    for index in range(30):
        cloud=PointCloud2();cloud.header.frame_id='pandar_xt32_forward'
        cloud.header.stamp.sec=50+index//10;cloud.header.stamp.nanosec=index%10*100_000_000
        if index==9: cloud.header.stamp.nanosec=800_000_000
        if index==10: cloud.header.stamp.sec=cloud.header.stamp.nanosec=0
        # A nonzero Z keeps frame zero's marker from being treated as a missing return.
        points=[(float(index),0.,.1,0.)]
        for cx in [-3+index*.1,3-index*.1]:
            points.extend((cx+x*.1,2+y*.1,z*.1,1.) for x in range(-3,4) for y in range(-2,3) for z in range(18))
        cloud.height=1;cloud.width=len(points);cloud.point_step=16;cloud.row_step=cloud.width*16
        cloud.fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(['x','y','z','intensity'])]
        cloud.data=b''.join(struct.pack('<4f',*p) for p in points)
        # Recorder delivery alternates between 20 and 180 ms per scan. The
        # sensor headers retain the actual 100 ms acquisition interval.
        receipt=80_000_000_000+index*100_000_000+(index%2)*80_000_000
        writer.write('/b2/points',serialize_message(cloud),80_800_000_000 if index==9 else receipt)
    writer.close()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--viewer',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    repo=Path(__file__).resolve().parents[1];args.output.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='tracking-',dir=args.output.resolve()))
    private=out/'private';(private/'build').mkdir(parents=True);shutil.copytree(repo/'config',private/'config');(private/'python').mkdir()
    profile=private/'config/profiles/rosbag.cfg'
    profile.write_text('ground_removal_enabled=0\nclustering_enabled=0\ndetection_enabled=0\ndetection_model=tiny\ndetection_min_score=.5\nroi_count=0\nimu_level_enabled=0\ncalibration_z_m=0\ntracking_enabled=1\n')
    (private/'python/detector_worker.py').write_text('''import os,struct,sys,time
from pathlib import Path
root=Path(__file__).parent
with (root/'starts.txt').open('a') as f:f.write(str(os.getpid())+'\\n')
q=struct.Struct('<4sQIf');r=struct.Struct('<4sQIfI');source=sys.stdin.buffer;sink=sys.stdout.buffer
def exact(n):
 b=b''
 while len(b)<n:
  c=source.read(n-len(b))
  if not c:raise SystemExit()
  b+=c
 return b
sink.write(r.pack(b'LDR1',0,0,0,20)+b'CPUExecutionProvider');sink.flush()
while True:
 tag,rev,count,score=q.unpack(exact(q.size));data=exact(count*12);index=round(struct.unpack_from('<f',data)[0])
 boxes=[[-3+index*.1,2,.9,.7,.6,1.8,0,.9,4],[3-index*.1,2,.9,.7,.6,1.8,0,.9,4]]
 if index<0:
  # The new source has a central person and two geometrically offscreen cars.
  boxes=[[0,2,.9,.7,.6,1.8,0,.94,4],[90,2,.9,4,2,1.8,0,.91,0],[-90,2,.9,4,2,1.8,0,.92,0]]
 if index in [4,5]:boxes[0][7]=.40
 if index==6:boxes.pop(0)
 if index==7:
  detail=b'One scan has invalid model input'
  sink.write(r.pack(b'LDE1',rev,0,0,len(detail))+detail);sink.flush();continue
 if index%2:boxes.reverse()
 time.sleep(.02);sink.write(r.pack(b'LDR1',rev,len(boxes),20,0)+b''.join(struct.pack('<9f',*b) for b in boxes));sink.flush()
''')
    viewer=private/'build/lidar_viewer';shutil.copy2(args.viewer.resolve(),viewer)
    bag=out/'recordings/fixture';target=bag.with_name('other');bag.parent.mkdir()
    write_fixture(bag);write_fixture(target)
    kitti=out/'kitti'/'000000.bin';kitti.parent.mkdir()
    points=[(-19.,0.,.1,1.)]
    points.extend((x*.2,y*.2,.1,.4) for x in range(-15,16) for y in range(-15,16))
    kitti.write_bytes(b''.join(struct.pack('<4f',*point) for point in points))
    target_profile=private/'config/profiles/kitti.cfg'
    # A straight view along Y keeps both cars outside the 3D viewport too.
    target_profile.write_text('ground_removal_enabled=0\nclustering_enabled=1\ndetection_enabled=0\n'
                              'calibration_yaw_deg=0\ncalibration_z_m=0\n'
                              'camera_yaw_rad=0\ncamera_pitch_rad=.55\ncamera_distance=20\n')
    chooser=out/'chooser';chooser.mkdir()
    picker=chooser/'zenity'
    picker.write_text('#!/bin/sh\nprintf "%s\\n" "$LIDAR_TEST_OPEN"\n');picker.chmod(0o755)
    config=out/'settings/lidar_viewer';config.mkdir(parents=True)
    (config/'detector.cfg').write_text(f'python={os.sys.executable}\nmodel_dir={private}\nprovider=cpu\n')
    (config/'data_folders.cfg').write_text(f'folder "{bag.parent}"\n')
    env=dict(os.environ,PATH=str(chooser)+os.pathsep+os.environ['PATH'],LIDAR_TEST_OPEN=str(kitti),XDG_CONFIG_HOME=str(out/'settings'),LIDAR_VIEWER_TRACKING_TRACE='1',LIDAR_VIEWER_DETECTOR_TRACE='1',LIDAR_VIEWER_UI_TRACE='1',LIDAR_VIEWER_CATALOG_TRACE='1',GSETTINGS_BACKEND='memory',NO_AT_BRIDGE='1')
    log_path=out/'viewer.log';before=settings_inventory(repo);result={'status':'started','checks':{},'output':str(out)};process=x11=window=None
    def log():return log_path.read_text(errors='replace')
    def tracks(after=0):
        return [tuple(map(float,m)) for m in re.findall(r'Track frame (\d+) id (\d+) class (\d+) confirmed (\d+) predicted (\d+) speed ([-.\de+]+) x ([-.\de+]+)',log()[after:])]
    def frames():return re.findall(r'Detector frame (\d+) revision (\d+)',log())
    def wait(condition,timeout=20):
        deadline=time.monotonic()+timeout
        while True:
            result=condition()
            if result:return result
            if process.poll() is not None:raise RuntimeError(log())
            if time.monotonic()>deadline:raise AssertionError('Timed out waiting for tracker GUI')
            time.sleep(.03)
    def check(name,value):
        result['checks'][name]=bool(value)
        if not value:raise AssertionError(name)
    try:
        x11=X11();subprocess.run(['xrdb','-merge'],input='Xft.dpi: 96\n',text=True,check=True)
        with log_path.open('wb') as stream:
            process=subprocess.Popen([str(viewer),str(bag),'--2d'],cwd=private,env=env,stdout=stream,stderr=subprocess.STDOUT)
            wait(lambda:x11.viewer_window() is not None);window=x11.viewer_window();x11.focus(window);x11.resize(window,1600,960);c=Controls(x11,window,log_path)
            c.click('tab_Objects');c.click('object_enable')
            wait(lambda:len(tracks())==2);initial=tracks();ids={t[1] for t in initial};left=min(initial,key=lambda t:t[-1])[1]
            for index in range(1,13):
                x11.key(window,'Right');wait(lambda:any(int(f[0])==index for f in frames()))
                current=[t for t in tracks() if t[0]==index]
                check(f'frame_{index}_keeps_ids_despite_order_or_occlusion',{t[1] for t in current}==ids)
                if index in [4,5]:
                    check(f'frame_{index}_uses_a_weak_observation_without_hiding_it',
                          re.search(fr'Track frame {index} id {int(left)} .*predicted 0 .* weak 1',log()) and
                          re.search(fr'Detector frame {index} revision \d+ boxes 2 full 2',log()))
                if index in [6,7]:check(f'frame_{index}_predicts_missing_object',any(t[1]==left and t[4]==1 for t in current))
                if index==7:
                    check('recoverable_detector_error_does_not_drop_confirmed_ids',
                          all(t[3]==1 and t[4]==1 for t in current))
            check('sensor_acquisition_clock_and_missing_stamp_fallback',
                  'Tracking clock frame 0 recording' in log() and 'Tracking clock frame 4 sensor' in log() and
                  all(f'Tracking clock frame {i} cadence' in log() for i in (9,10,11)) and
                  'Tracking clock frame 12 sensor' in log())
            last=[t for t in tracks() if t[0]==12]
            check('reacquisition_confirms_same_ids_and_sensor_time_speed',all(t[3]==1 and t[4]==0 and abs(t[5]-1)<.2 for t in last))
            paused=tracks();requests=frames();time.sleep(1.1)
            check('pause_does_not_age_tracks',tracks()==paused and frames()==requests)
            c.click('tab_Objects');c.enter('object_score',.95);c.enter('object_score',.5);c.click('object_targets_clear');time.sleep(.2)
            check('score_and_class_filters_do_not_age_or_rerun',tracks()==paused and frames()==requests)
            c.click('object_targets_all')
            x11.key(window,'r');c.drag((800,300),(1100,570));c.click('roi_apply');time.sleep(.4)
            check('roi_apply_reuses_neural_result_and_tracking',tracks()==paused and frames()==requests)
            c.click('tab_Objects');capture(x11,window,out/'01_confirmed_tracks.png')
            c.click('tracking_ids');c.click('tracking_ids');wait(lambda:len(tracks())>len(paused))
            check('ids_toggle_keeps_worker_and_inference',frames()==requests and len((private/'python/starts.txt').read_text().splitlines())==1)
            check('explicit_reenable_allocates_fresh_ids',not ({t[1] for t in tracks()[-2:]} & ids))
            old_ids={t[1] for t in tracks()[-2:]};x11.key(window,'Left');wait(lambda:len(frames())>len(requests))
            check('backward_seek_resets_ids',not ({t[1] for t in tracks()[-2:]} & old_ids) and 'Track reset: seek or loop' in log())
            c.chord('s');saved=out/'settings/lidar_viewer/profiles/rosbag.cfg'
            check('tracking_preference_is_saved','tracking_enabled=1\n' in (saved if saved.exists() else profile).read_text())
            # Real playback advances detections while sidebar controls own focus.
            old=len(frames());x11.key(window,'space');wait(lambda:len(frames())>=old+5);x11.key(window,'space');time.sleep(.3)
            check('tracking_playback_keeps_one_inference_process',len((private/'python/starts.txt').read_text().splitlines())==1)
            samples=[float(s) for s in re.findall(r'^Status sample ([.\de+]+)$',log(),re.M)]
            check('status_metrics_refresh_at_readable_intervals',len(samples)>=4 and all(b-a>=.99 for a,b in zip(samples,samples[1:])))
            capture(x11,window,out/'02_sidebar_playback.png')

            def first_tracks(after):
                return [(t[1],t[4]) for t in tracks(after) if t[0]==0]
            def restart_ids(after,name):
                wait(lambda: len(first_tracks(after))>=2)
                check(name,set(first_tracks(after))=={(1,0),(2,0)})

            rewind=len(log())
            c.click('timeline',.001)
            restart_ids(rewind,'rewinding_to_first_frame_restarts_ids')

            near_end=len(log())
            c.click('timeline',.89)
            wait(lambda: any(25<=t[0]<29 for t in tracks(near_end)))
            loop=len(log())
            c.click('playback_toggle')
            restart_ids(loop,'automatic_loop_restarts_ids_without_old_predictions')
            check('automatic_loop_rolls_over_after_last_frame',any(t[0]==29 for t in tracks(loop)))
            c.click('playback_toggle')

            c.click('playback_loop')
            last_frame=len(log())
            c.click('timeline',.999)
            wait(lambda: any(t[0]==29 for t in tracks(last_frame)))
            replay=len(log())
            c.click('playback_toggle')
            restart_ids(replay,'play_at_end_restarts_when_loop_is_off')
            c.click('playback_toggle')

            before_switch=len(log())
            c.click('open_input')
            target_row=re.compile(r'^Source row: "'+re.escape(str(target))+r'" \| select ([\d.-]+) ([\d.-]+) .* \| available 1$',re.M)
            # The source menu moves when ImGui finishes sizing it.
            def settled_source_row():
                rows=target_row.findall(log()[before_switch:])
                return rows[-1] if len(rows)>=2 and rows[-1]==rows[-2] else None
            row=wait(settled_source_row)
            x11.click(window,*(round(float(value)) for value in row))
            wait(lambda: f'Opened bag: "{target}"' in log()[before_switch:])
            new_tracks=lambda: re.findall(r'^Track frame 0 id (\d+) .* predicted (\d+)',log()[before_switch:],re.M)
            wait(lambda: len(new_tracks())>=2)
            check('new_recording_restarts_ids_and_drops_old_predictions',set(new_tracks())=={('1','0'),('2','0')})
            check('switching_recordings_reuses_the_detector_worker',len((private/'python/starts.txt').read_text().splitlines())==1)
            c.click('tab_Objects')
            c.enter('object_score',.73)
            c.click('object_targets_clear');c.click('object_target_3')
            switch=len(log())
            c.click('open_input');c.click('open_input_file')
            wait(lambda: f'Opened point cloud: "{kitti}"' in log()[switch:])
            check('profile_switch_keeps_learned_method_and_detects_first_paused_scan',
                  wait(lambda: re.search(r'Detector frame 0 revision \d+ boxes 1 full 3',log()[switch:])))
            check('profile_switch_reuses_the_active_worker',len((private/'python/starts.txt').read_text().splitlines())==1)
            c.click('tab_Objects');c.chord('s')
            saved=out/'settings/lidar_viewer/profiles/kitti.cfg'
            effective=(saved if saved.exists() else target_profile).read_text()
            check('profile_switch_keeps_targets_score_and_tracking',
                  all(line in effective.splitlines() for line in
                      ('detection_enabled=1','detection_model=tiny','detection_classes=8','tracking_enabled=1')) and
                  abs(float(re.search(r'^detection_min_score=(.+)$',effective,re.M)[1])-.73)<1e-5)
            check('profile_switch_starts_new_tracks_with_the_new_scan',
                  {(t[1],t[4]) for t in tracks(switch)}=={(1,0),(2,0),(3,0)})
            for view in ('2D','3D'):
                c.click('camera_'+view)
                # Use the same paused scan and cached detections in both captures.
                person_only=capture(x11,window,out/f'03_{view}_person_only.png')
                request_count=len(frames())
                c.click('object_target_0')
                c.rect('object_target_0')
                with_offscreen=capture(x11,window,out/f'04_{view}_offscreen_cars.png')
                check(f'{view}_offscreen_cars_do_not_add_edge_badges',
                      changed_pixels(person_only,with_offscreen,(355,132,1580,785))==0)
                check(f'{view}_target_filter_reuses_cached_inference',len(frames())==request_count)
                c.click('object_target_0')
            check('original_profiles_unchanged',before==settings_inventory(repo));result['status']='passed'
    except Exception as error:
        result.update(status='failed',error=str(error),traceback=traceback.format_exc())
        if x11 and window and process and process.poll() is None:
            try:capture(x11,window,out/'failure.png')
            except Exception:pass
    finally:
        if process and process.poll() is None:process.terminate();process.wait(timeout=5)
        if x11:x11.close()
        (out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    return 0 if result['status']=='passed' else 1


if __name__=='__main__':raise SystemExit(main())
