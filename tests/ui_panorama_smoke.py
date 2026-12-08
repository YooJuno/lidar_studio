#!/usr/bin/env python3
"""Private Xvfb: panorama projection, yaw, four views, navigation and playback."""
import argparse,json,math,os,shutil,struct,subprocess,tempfile,time,traceback
from pathlib import Path

import numpy as np

from ui_controls import Controls
from ui_gl_smoke import X11,capture,changed_pixels,settings_inventory


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--viewer',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();repo=Path(__file__).resolve().parents[1]
    args.output.mkdir(parents=True,exist_ok=True);out=Path(tempfile.mkdtemp(prefix='panorama-',dir=args.output.resolve()))
    private=out/'private';(private/'build').mkdir(parents=True);shutil.copytree(repo/'config',private/'config')
    default_profile=private/'config/profiles/default.cfg'
    default_profile.write_text(
        'ground_removal_enabled=0\nclustering_enabled=0\ndetection_enabled=0\nroi_count=0\n'
        'imu_level_enabled=0\ngrid_enabled=0\npoint_size=6\ncolor_mode=2\n'
        'calibration_roll_deg=17\ncalibration_pitch_deg=-11\ncalibration_yaw_deg=0\ncalibration_z_m=2.2\n'
        'camera_yaw_rad=.37\ncamera_pitch_rad=.21\ncamera_distance=29\n')
    viewer=private/'build/lidar_studio';shutil.copy2(args.viewer.resolve(),viewer)
    clouds=private/'sequence';clouds.mkdir()
    def point(bearing,elevation,distance):
        yaw=-math.radians(bearing);pitch=math.radians(elevation)
        return distance*math.cos(pitch)*math.cos(yaw),distance*math.cos(pitch)*math.sin(yaw),distance*math.sin(pitch),.5
    for frame in range(12):
        # Enough returns for the software GL canvas cache at the test window size.
        points=[point(column*360/1024-180,-20+ring*35/63,35+8*math.sin(column*.025)+frame)
                for ring in range(64) for column in range(1024)]
        # A far return comes LAST at exactly the same direction. The depth
        # buffer must retain the 10 m return in the distance palette.
        points.extend([point(-120,0,2),point(-60,0,5),point(30,0,10),point(30,0,60),(0,0,0,.5)])
        points.extend([point(0,0,10),point(180,0,2),point(-90,0,20),point(90,0,5)])
        points.extend([point(20,8,10),point(44.8,6,10),point(44.8,6,60),point(-44.8,6,10),
                       point(49.8,9,10),point(50.2,12,10)])
        (clouds/f'{frame:04d}.bin').write_bytes(b''.join(struct.pack('<4f',*p) for p in points))
    env=dict(os.environ,XDG_CONFIG_HOME=str(out/'settings'),LIDAR_VIEWER_UI_TRACE='1')
    saved=out/'settings/lidar_viewer/profiles/default.cfg'
    before=settings_inventory(repo);result={'status':'started','checks':{},'output':str(out)}
    process=x=window=None
    def check(name,value):
        result['checks'][name]=bool(value)
        if not value:raise AssertionError(name)
    def save():
        profile_before = saved if saved.exists() else default_profile
        prior_stat = profile_before.stat()
        c.chord('s')
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            profile = saved if saved.exists() else default_profile
            current = profile.stat()
            if (profile != profile_before or current.st_ino != prior_stat.st_ino or
                    current.st_mtime_ns != prior_stat.st_mtime_ns):
                return dict(line.split('=',1) for line in profile.read_text().splitlines() if '=' in line)
            if process.poll() is not None:
                raise RuntimeError('Viewer exited before saving the panorama profile')
            time.sleep(.05)
        raise AssertionError('Panorama profile was not saved')
    def view(prefs):
        return tuple(float(prefs['panorama_'+key]) for key in ['center_deg','elevation_deg','horizontal_fov','vertical_fov'])
    def color_close(pixel,expected):
        return all(abs(channel-target)<=5 for channel,target in zip(pixel,expected))
    def wait_for_canvas(process, log_path):
        deadline = time.monotonic() + 20
        while not (window := x.viewer_window()):
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(log_path.read_text(errors='replace'))
            time.sleep(.05)
        x.focus(window)
        x.resize(window, 1600, 960)
        Controls(x, window, log_path).rect('camera_Panorama')
        time.sleep(.3)
        return window
    try:
        x=X11();subprocess.run(['xrdb','-merge'],input='Xft.dpi: 96\n',text=True,check=True)
        for run in range(2):
            log_path=out/f'viewer-{run}.log'
            with log_path.open('wb') as log:
                process=subprocess.Popen([str(viewer),str(clouds),'--panorama'],cwd=private,env=env,stdout=log,stderr=subprocess.STDOUT)
                window = wait_for_canvas(process, log_path)
                c = Controls(x, window, log_path)
                prefs=save()
                if run==1:
                    check('panorama_navigation_restored_on_launch',view(prefs)==last_view and prefs['projection_mode']=='panorama')
                    check('four_views_restored_on_launch',prefs['panorama_four_views']=='1')
                    check('four_view_horizontal_zoom_restored_on_launch',
                          float(prefs['panorama_sector_horizontal_fov'])==last_sector_fov)
                    capture(x,window,out/'05_restored.png')
                    process.terminate();process.wait(timeout=5);process=None;break
                check('cli_and_auto_fit_use_sensor_elevation',prefs['projection_mode']=='panorama' and
                      prefs['panorama_four_views']=='0' and abs(view(prefs)[1]+2.5)<.01 and abs(view(prefs)[3]-39)<.01)
                image=capture(x,window,out/'01_distance.png')
                # ComputeUiLayout at 1600 x 960: canvas (352,72,1232,718).
                def bearing_pixel(degrees):return round(352+1232*(.5+degrees/360))
                px=bearing_pixel(30);py=round(72+718*(.5-2.5/39))
                pixel=image.getpixel((px,py))
                expected = (50, 115, 147)  # Near-weighted distance colors at 10 m on the 0–80 m scale.
                check('gpu_projection_undoes_alignment_and_keeps_nearest_return',
                      color_close(pixel,expected))
                greens=[image.getpixel((bearing_pixel(angle),py))[1] for angle in (-120,-60,30)]
                check('near_distances_are_bright_and_distinct',
                      greens[0]>=80 and greens[1]-greens[0]>=8 and greens[2]-greens[1]>=12)
                still = capture(x, window, out/'01_paused.png')
                check('repeated_paint_preserves_paused_pixels', changed_pixels(image, still, (500,220,1500,730)) == 0)

                c.click('panorama_four_views')
                sectors=capture(x,window,out/'07_four_views.png')
                left_center,right_center=660,1276
                def sector_x(center,delta):
                    return round(center+616*delta/100)
                def sector_y(top,elevation=0):
                    return round(top+359*(.5-(elevation+2.5)/39))
                top,bottom=sector_y(72),sector_y(431)
                front=(left_center,top);rear=(right_center,top)
                left=(left_center,bottom);right=(right_center,bottom)
                check('four_views_route_all_directions_to_their_centers',
                      color_close(sectors.getpixel(front),expected) and
                      color_close(sectors.getpixel(rear),image.getpixel((bearing_pixel(-120),py))) and
                      color_close(sectors.getpixel(left),image.getpixel((bearing_pixel(-90),py))) and
                      color_close(sectors.getpixel(right),image.getpixel((bearing_pixel(-60),py))))
                upper_overlap=sector_y(72,6);lower_overlap=sector_y(431,6)
                check('overlap_shows_returns_in_each_adjacent_pane_with_near_depth',
                      all(color_close(sectors.getpixel(position),expected) for position in [
                          (sector_x(left_center,44.8),upper_overlap),
                          (sector_x(right_center,44.8-90),lower_overlap),
                          (sector_x(left_center,-44.8),upper_overlap),
                          (sector_x(left_center,-44.8+90),lower_overlap)]))
                seam_y=sector_y(72,9)
                check('point_sprite_is_clipped_at_the_quadrant_boundary',
                      color_close(sectors.getpixel((966,seam_y)),expected) and
                      not color_close(sectors.getpixel((969,seam_y)),expected))
                check('front_overlap_stops_at_50_degrees',
                      not color_close(sectors.getpixel((966,sector_y(72,12))),expected) and
                      color_close(sectors.getpixel((sector_x(right_center,50.2-90),sector_y(431,12))),expected))

                x.wheel(window,left_center,251,1)
                zoomed=save()
                sector_width=float(zoomed['panorama_sector_horizontal_fov'])
                _,elevation,_,sector_height=view(zoomed)
                check('four_view_wheel_preserves_aspect_ratio',
                      sector_width<100 and abs(sector_width/sector_height-100/39)<.01)
                image_zoomed=capture(x,window,out/'07_four_views_zoomed.png')
                zoomed_marker=(round(left_center+616*20/sector_width),
                               round(72+359*(.5-(8-elevation)/sector_height)))
                check('four_view_points_follow_both_zoom_axes',color_close(image_zoomed.getpixel(zoomed_marker),expected))
                x.wheel(window,left_center,251,-1)
                restored=save()
                check('four_view_wheel_zoom_out_restores_both_axes',
                      abs(float(restored['panorama_sector_horizontal_fov'])-100)<.01 and
                      abs(view(restored)[3]-39)<.01)

                c.click('tab_Align');c.enter('##Yaw',90)
                rotated=capture(x,window,out/'08_four_views_yaw.png')
                check('positive_yaw_moves_sensor_front_to_the_left_pane',
                      color_close(rotated.getpixel(left),expected) and
                      color_close(rotated.getpixel(front),sectors.getpixel(right)))
                c.click('panorama_four_views')
                rotated=capture(x,window,out/'09_continuous_yaw.png')
                check('positive_yaw_also_rotates_the_continuous_panorama',
                      color_close(rotated.getpixel((bearing_pixel(-90),py)),expected) and
                      color_close(rotated.getpixel((bearing_pixel(0),py)),sectors.getpixel(right)))
                c.enter('##Yaw',0);c.click('tab_View')
                c.click('panorama_color');x.key(window,'End');x.key(window,'Return');time.sleep(.2)
                colored=capture(x,window,out/'02_point_colors.png');p=colored.getpixel((px,py))
                check('existing_point_colors_are_available',min(p[:3])>170)
                c.click('panorama_color');x.key(window,'Home');x.key(window,'Return');time.sleep(.1)
                x.wheel(window,1020,400,6);time.sleep(.2);zoom=save()
                check('wheel_zooms_without_moving_3d_camera',view(zoom)[2]<200 and abs(float(zoom['camera_3d_yaw_rad'])-.37)<1e-5)
                c.drag((950,430),(1120,475));moved=save()
                check('drag_pans_the_panorama',view(moved)!=view(zoom))
                moved_image = capture(x, window, out/'02_panned.png')
                check('navigation_repaints_the_cloud', changed_pixels(image, moved_image, (500,220,1500,730)) > 500)
                c.click('panorama_four_views')
                for y in (190,549):
                    before_zoom=view(save())
                    x.wheel(window,660,y,1);time.sleep(.2)
                    after_zoom=view(save())
                    pane_y=(y-72)%359
                    anchor=lambda camera: camera[1]+(.5-pane_y/359)*camera[3]
                    check(f'elevation_zoom_anchors_in_pane_at_y_{y}',
                          after_zoom[3]<before_zoom[3] and abs(anchor(before_zoom)-anchor(after_zoom))<.02)
                c.click('panorama_reset')
                c.click('panorama_four_views')
                unwrapped=view(save())
                check('four_view_zoom_and_fit_preserve_continuous_horizontal_bookmark',
                      unwrapped[0]==view(moved)[0] and unwrapped[2]==view(moved)[2])
                # Both layouts share elevation settings while 360 keeps its own bearing controls.
                moved=save()
                x.key(window,'Right');time.sleep(.3);next_frame=save()
                check('next_frame_keeps_panorama_view',view(next_frame)==view(moved))
                c.click('camera_3D');three=save()
                check('three_d_bookmark_is_preserved',abs(float(three['camera_yaw_rad'])-.37)<1e-5 and abs(float(three['camera_pitch_rad'])-.21)<1e-5 and abs(float(three['camera_distance'])-29)<1e-4)
                c.click('camera_2D');c.drag((850,430),(920,460));top=save()
                c.click('camera_Panorama');check('returning_to_panorama_keeps_zoom',view(save())==view(moved))
                c.click('camera_2D');restored=save()
                check('two_d_bookmark_is_preserved',all(restored[k]==top[k] for k in ['camera_target_x','camera_target_y','camera_yaw_rad','camera_distance']))
                c.click('camera_Panorama');c.click('panorama_reset');reset=save()
                check('reset_fits_the_full_scan',view(reset)[2]==360 and abs(view(reset)[3]-39)<.01)
                x.key(window,'space');first=capture(x,window,out/'03_playing.png');time.sleep(.35)
                second=capture(x,window,out/'04_playing_later.png');x.key(window,'space')
                check('panorama_playback_continues',changed_pixels(first,second,(500,220,1500,730))>500)
                c.click('panorama_four_views')
                x.wheel(window,left_center,251,1)
                last_prefs=save()
                last_view=view(last_prefs)
                last_sector_fov=float(last_prefs['panorama_sector_horizontal_fov'])
                check('four_view_zoom_is_saved',last_sector_fov<100)
                process.terminate();process.wait(timeout=5);process=None;window=None
        # Dataset files already store their chosen coordinate space. A CLI
        # open must not subtract the floor before the spherical projection.
        samples = private/'below_sensor.npy'
        bearings = np.deg2rad(np.arange(360))
        ring = np.column_stack((12*np.cos(bearings),12*np.sin(bearings),np.full(360,-2),np.full(360,.5)))
        np.save(samples,np.vstack((ring,[2,0,-1/3,.5])).astype('<f4'))
        dataset_profile=private/'config/profiles/dataset.cfg'
        with dataset_profile.open('a') as profile:
            profile.write('\ncalibration_yaw_deg=90\n')
        dataset_saved=saved.with_name('dataset.cfg')
        dataset_saved.parent.mkdir(parents=True,exist_ok=True)
        dataset_saved.write_text('calibration_yaw_deg=90\n')
        dataset_log = out/'viewer-dataset.log'
        with dataset_log.open('wb') as log:
            process = subprocess.Popen([str(viewer), str(samples), '--point-review', '--panorama'],
                                       cwd=private, env=env, stdout=log, stderr=subprocess.STDOUT)
            window = wait_for_canvas(process, dataset_log)
            scan = capture(x, window, out/'06_stored_elevation.png')
            # Samples adds a workspace bar above the 1600 x 960 canvas.
            # The fitted ring center is midway between y=116 and y=790.
            sample_center_y = (116 + 790) // 2
            check('npy_points_keep_stored_elevation_on_cli_open',
                  sum(abs(r-45)<=5 and abs(g-121)<=5 and abs(b-145)<=5
                      for r,g,b in scan.crop((890, sample_center_y-2, 1050, sample_center_y+2)).getdata()) > 60)
            check('stored_dataset_coordinates_ignore_sensor_yaw',
                  any(color_close(pixel,(90,89,151))
                      for pixel in scan.crop((966, sample_center_y-2, 971, sample_center_y+2)).getdata()))
            process.terminate();process.wait(timeout=5);process=None;window=None
        check('original_profiles_unchanged',settings_inventory(repo)==before);result['status']='passed'
    except Exception as error:
        result.update(status='failed',error=str(error),traceback=traceback.format_exc())
        if process and process.poll() is None and window:
            try:capture(x,window,out/'failure.png')
            except Exception:pass
    finally:
        if process and process.poll() is None:process.terminate();process.wait(timeout=5)
        if x:x.close()
        (out/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    return 0 if result['status']=='passed' else 1

if __name__=='__main__':raise SystemExit(main())
