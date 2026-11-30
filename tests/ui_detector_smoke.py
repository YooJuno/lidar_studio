#!/usr/bin/env python3
"""Private Xvfb: asynchronous detector protocol integration and playback.
The test worker exercises UI scheduling only; real model correctness is tested
by test_centerpoint.py --model-dir with the original downloaded ONNX weights.
"""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
import traceback
from ui_gl_smoke import X11,capture,changed_pixels,settings_inventory
from ui_playback_smoke import write_fixture
from ui_controls import Controls


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--viewer',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();repo=Path(__file__).resolve().parents[1]
    args.output.mkdir(parents=True,exist_ok=True);out=Path(tempfile.mkdtemp(prefix='detector-ui-',dir=args.output.resolve()))
    private=out/'private';(private/'build').mkdir(parents=True);shutil.copytree(repo/'config',private/'config')
    (private/'python').mkdir()
    (private/'config/profiles/rosbag.cfg').write_text('ground_removal_enabled=0\nclustering_enabled=0\ndetection_enabled=1\ndetection_model=tiny\nroi_enabled=0\nroi_count=0\nimu_level_enabled=0\ncalibration_z_m=.57\ncolor_mode=0\n')
    # Versioned protocol fixture, deliberately slower than some UI frames.
    (private/'python/detector_worker.py').write_text('''import sys,struct,time,os
from pathlib import Path
folder=Path(__file__).parent
with (folder/'starts.txt').open('a') as log:log.write(str(os.getpid())+'\\n')
hold=folder/'hold_inference'
held=folder/'held_revision'
fail=folder/'fail_inference'
source=sys.stdin.buffer;sink=sys.stdout.buffer
q=struct.Struct('<4sQIf');r=struct.Struct('<4sQIfI')
def exact(n):
 b=b''
 while len(b)<n:
  c=source.read(n-len(b))
  if not c:raise SystemExit()
  b+=c
 return b
time.sleep(.4);sink.write(r.pack(b'LDR1',0,0,0,20)+b'CPUExecutionProvider');sink.flush()
while True:
 magic,revision,count,score=q.unpack(exact(q.size));exact(count*12);time.sleep(.07)
 if fail.exists():
  fail.unlink()
  raise SystemExit(1)
 if hold.exists():
  marker=held.with_suffix('.tmp')
  marker.write_text(str(revision))
  marker.replace(held)
  deadline=time.monotonic()+6
  while hold.exists() and time.monotonic()<deadline:time.sleep(.01)
 sink.write(r.pack(b'LDR1',revision,2,70,0)+struct.pack('<9f',-3,2,.8,1,.7,1.6,.5,.8,4)+struct.pack('<9f',4,2,.8,4,2,1.6,0,.8,0));sink.flush()
''')
    viewer=private/'build/lidar_viewer';shutil.copy2(args.viewer.resolve(),viewer)
    bag=out/'fixture';write_fixture(bag)
    config=out/'settings/lidar_viewer';config.mkdir(parents=True)
    (config/'detector.cfg').write_text(f'python={os.sys.executable}\nmodel_dir={private}\nshort_range_model_dir={private}\nprovider=cpu\n')
    env=dict(os.environ,XDG_CONFIG_HOME=str(out/'settings'),LIDAR_VIEWER_DETECTOR_TRACE='1',LIDAR_VIEWER_UI_TRACE='1',GSETTINGS_BACKEND='memory',NO_AT_BRIDGE='1')
    before=settings_inventory(repo);result={'status':'started','checks':{},'output':str(out)}
    process=x11=window=None;log_path=out/'viewer.log'
    def rows():return [tuple(map(int,m)) for m in re.findall(r'Detector frame (\d+) revision (\d+) boxes (\d+) full (\d+)',log_path.read_text(errors='replace'))]
    def averages():return [tuple(map(float,m)) for m in re.findall(r'Stage averages: ground (\d+) ([-.\d]+) object (\d+) ([-.\d]+)',log_path.read_text(errors='replace'))]
    def wait(condition,timeout=20):
        deadline=time.monotonic()+timeout
        while not condition():
            if process.poll() is not None:raise RuntimeError(log_path.read_text(errors='replace'))
            if time.monotonic()>deadline:raise AssertionError('Timed out waiting for detector UI')
            time.sleep(.05)
    def check(name,value):
        result['checks'][name]=bool(value)
        if not value:raise AssertionError(name)
    try:
        x11=X11();subprocess.run(['xrdb','-merge'],input='Xft.dpi: 96\n',text=True,check=True)
        with log_path.open('wb') as log:
            process=subprocess.Popen([str(viewer),str(bag),'--2d','--play','--detect'],env=env,stdout=log,stderr=subprocess.STDOUT)
            wait(lambda:x11.viewer_window() is not None);window=x11.viewer_window();x11.focus(window);x11.resize(window,1600,960)
            controls=Controls(x11,window,log_path)
            icon=subprocess.check_output(['xprop','-id',str(window),'_NET_WM_ICON'],text=True,env=dict(env,LC_ALL='C'))
            check('native_window_has_multi_resolution_app_icon','32 x 32' in icon and '128 x 128' in icon)
            wait(lambda:len(rows())>=5);initial=rows()[-1]
            for tab in ['Objects','View','Ground','ROI','Objects']:controls.click('tab_'+tab)
            wait(lambda:rows()[-1][0]>initial[0]+3)
            check('tabs_do_not_pause_detected_playback',True)
            capture(x11,window,out/'01_playing_objects.png')
            controls.click('playback_toggle');time.sleep(.5);paused=rows();time.sleep(.5)
            check('explicit_pause_holds_frame_and_reuses_result',rows()==paused)
            time.sleep(1.1);sample=averages()[-1]
            check('separate_stage_averages_exclude_disabled_ground',sample[0]==0 and sample[1]==-1 and sample[2]>0)
            check('object_average_counts_ipc_and_excludes_model_startup',65<=sample[3]<300)
            time.sleep(1.1)
            check('paused_redraw_does_not_bias_processing_average',averages()[-1]==sample)
            ticks=[float(t)for t in re.findall(r'Status sample ([-.\d]+)',log_path.read_text())]
            check('runtime_labels_refresh_at_most_once_per_second',all(b-a>=.99 for a,b in zip(ticks,ticks[1:])))

            # Keep the worker on the next scan long enough to inspect the
            # intermediate paint without depending on its normal timing.
            crop = (380, 180, 1540, 750)
            hold = private/'python/hold_inference'
            held = private/'python/held_revision'
            complete_scene = capture(x11, window, out/'paired_before.png')
            hold.touch()
            try:
                controls.click('playback_next')
                wait(held.is_file, timeout=4)
                pending_scene = capture(x11, window, out/'paired_pending.png')
                check('inference_keeps_the_entire_previous_scene_visible',
                      rows() == paused and changed_pixels(complete_scene, pending_scene, crop) == 0)
            finally:
                hold.unlink(missing_ok=True)
            wait(lambda: len(rows()) > len(paused))
            time.sleep(.15)
            check('matching_result_advances_the_cloud_and_boxes',
                  rows()[-1][0] == paused[-1][0] + 1 and rows()[-1][2] == paused[-1][2] and
                  changed_pixels(complete_scene, capture(x11, window, out/'paired_next.png'), crop) > 80)
            paused = rows()

            # A nonadjacent seek supersedes a held result. Receiving the old
            # inference must not present its scan or put its boxes on the seek.
            held.unlink()
            hold.touch()
            try:
                controls.click('playback_next')
                wait(held.is_file, timeout=4)
                stale_revision = int(held.read_text())
                controls.click('timeline', .75)
            finally:
                hold.unlink(missing_ok=True)
            wait(lambda: len(rows()) > len(paused))
            check('seek_discards_the_superseded_detector_result',
                  all(result[1] != stale_revision for result in rows()[len(paused):]) and
                  abs(rows()[-1][0] - paused[-1][0]) > 5)
            paused = rows()

            controls.enter('playback_speed', .1, ctrl_click=True)
            held.unlink(missing_ok=True)
            hold.touch()
            try:
                controls.click('playback_toggle')
                offset = log_path.stat().st_size
                controls.click('playback_next')
                wait(held.is_file, timeout=4)
                selected_revision = int(held.read_text())
                controls.click('playback_toggle')
                controls.rect('playback_paused', after=offset)
                controls.rect('timeline_seeking', after=offset)
                check('pending_manual_step_remains_visible_when_paused', rows() == paused)
            finally:
                hold.unlink(missing_ok=True)
            wait(lambda: len(rows()) > len(paused), timeout=4)
            check('pause_preserves_the_selected_frame_and_its_detector_result',
                  rows()[-1][:2] == (paused[-1][0] + 1, selected_revision))
            paused = rows()
            time.sleep(.35)
            check('manual_step_finishes_in_the_paused_state', rows() == paused)
            controls.enter('playback_speed', 10, ctrl_click=True)

            before_score=capture(x11,window,out/'score_before.png')
            controls.enter('object_score',.95);controls.chord('s')
            profile=out/'settings/lidar_viewer/profiles/rosbag.cfg'
            def score():return float(re.search(r'^detection_min_score=(.*)$',(profile if profile.exists() else private/'config/profiles/rosbag.cfg').read_text(),re.M)[1])
            check('score_accepts_direct_hundredth_input',abs(score()-.95)<1e-5)
            left,top,right,bottom=controls.rect('object_score')
            x11.click(window,int(right-15),int((top+bottom)*.5));controls.chord('s')
            check('score_plus_steps_by_one_hundredth',abs(score()-.96)<1e-5)
            x11.click(window,int(right-49),int((top+bottom)*.5));controls.chord('s')
            check('score_minus_steps_by_one_hundredth',abs(score()-.95)<1e-5)
            after_score=capture(x11,window,out/'score_after.png')
            check('score_filter_is_instant_without_reinference',rows()==paused)
            check('higher_score_hides_actual_boxes',changed_pixels(before_score,after_score,(380,180,1540,750))>80)
            controls.enter('object_score',.2)
            all_targets=capture(x11,window,out/'targets_all.png')
            controls.click('object_targets_clear');time.sleep(.2)
            no_targets=capture(x11,window,out/'targets_none.png')
            check('clearing_targets_hides_boxes_without_inference',rows()==paused and changed_pixels(all_targets,no_targets,(380,180,1540,750))>80)
            controls.click('object_target_3');time.sleep(.2)
            person_targets=capture(x11,window,out/'targets_person.png')
            check('person_only_filters_cached_model_classes',rows()==paused and changed_pixels(no_targets,person_targets,(380,180,1540,750))>80)
            controls.chord('s');time.sleep(.2)
            saved=private/'config/profiles/rosbag.cfg'
            user=out/'settings/lidar_viewer/profiles/rosbag.cfg'
            if user.is_file():saved=user
            check('selected_classes_are_saved_in_profile','detection_classes=8\n' in saved.read_text())

            controls.click('camera_Panorama')
            panorama_person=capture(x11,window,out/'panorama_detection.png')
            controls.click('object_target_3')
            panorama_empty=capture(x11,window,out/'panorama_detection_hidden.png')
            check('panorama_projects_and_filters_detections_without_reinference',
                  rows()==paused and changed_pixels(panorama_person,panorama_empty,(365,180,1540,750))>80)
            controls.click('object_target_3')
            controls.click('camera_2D')

            # Geometric methods never present their boxes as person/car labels.
            def method(index):
                controls.click('object_method');x11.key(window,'Home')
                for _ in range(index):x11.key(window,'Down')
                x11.key(window,'Return');time.sleep(.4)
            method(1);capture(x11,window,out/'clusters_3d.png')
            check('geometric_method_does_not_invoke_neural_worker',rows()==paused)
            method(0);time.sleep(.3)
            check('method_switch_reuses_same_model_process',len((private/'python/starts.txt').read_text().splitlines())==1)
            controls.click('object_enable');time.sleep(.2);controls.click('object_enable');time.sleep(.3)
            check('disable_enable_reuses_model_and_current_result',rows()==paused and len((private/'python/starts.txt').read_text().splitlines())==1)
            time.sleep(.2);settled=len(rows());x11.key(window,'r')
            controls.drag((800,300),(1100,570));controls.click('roi_apply');time.sleep(.4)
            check('roi_edit_reuses_full_scene_neural_result',len(rows())==settled)
            controls.click('playback_toggle');wait(lambda:len(rows())>settled+3)
            check('resume_continues_current_revision_detection',True)
            capture(x11,window,out/'02_resumed_roi.png')
            # A different neural model requires a fresh session, then keeps it.
            controls.click('playback_toggle');time.sleep(.4);controls.click('tab_Objects')
            old_count=len(rows());method(3);wait(lambda:len(rows())>old_count)
            check('quality_model_starts_its_own_worker',len((private/'python/starts.txt').read_text().splitlines())==2)
            capture(x11,window,out/'03_quality_model.png')
            old_count=len(rows());method(1);method(3);time.sleep(.3)
            check('return_to_same_quality_model_reuses_worker',len(rows())==old_count and len((private/'python/starts.txt').read_text().splitlines())==2)

            controls.click('timeline', .997)
            wait(lambda: rows()[-1][0] == 119)
            time.sleep(.15)
            last_scene = capture(x11, window, out/'loop_last.png')
            last_rows = rows()
            held.unlink()
            hold.touch()
            try:
                controls.click('playback_toggle')
                wait(held.is_file, timeout=4)
                wrapping = capture(x11, window, out/'loop_pending.png')
                check('loop_waits_for_the_first_frame_and_its_boxes',
                      rows() == last_rows and changed_pixels(last_scene, wrapping, crop) == 0)
                controls.click('playback_toggle')
            finally:
                hold.unlink(missing_ok=True)
            time.sleep(.4)
            check('pause_discards_the_held_automatic_advance',
                  rows() == last_rows and changed_pixels(last_scene,
                      capture(x11, window, out/'loop_paused.png'), crop) == 0)
            controls.click('playback_toggle')
            wait(lambda: any(result[0] == 0 for result in rows()[len(last_rows):]))
            controls.click('playback_toggle')

            # Model process failure during an adjacent step must still let
            # the point cloud advance. Hide boxes to observe the cloud alone.
            controls.click('object_targets_clear')
            before_failure = capture(x11, window, out/'before_worker_failure.png')
            (private/'python/fail_inference').touch()
            controls.click('playback_next')
            wait(lambda: not (private/'python/fail_inference').exists(), timeout=4)
            time.sleep(.35)
            failed_scene = capture(x11, window, out/'after_worker_failure.png')
            check('worker_failure_releases_the_held_cloud',
                  changed_pixels(before_failure, failed_scene, crop) > 80)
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
