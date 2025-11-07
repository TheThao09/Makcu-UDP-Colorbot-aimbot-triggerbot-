import customtkinter as ctk 
import threading 
import queue 
import time 
import math 
import numpy as np 
import cv2 
import tkinter as tk 
import os 
import json 
import logging 
from cyndilib .finder import Finder 
from cyndilib .receiver import Receiver 
from cyndilib .wrapper .ndi_recv import RecvColorFormat ,RecvBandwidth 
from cyndilib .video_frame import VideoFrameSync 
from cyndilib .audio_frame import AudioFrameSync 
from config import config 
from mouse import Mouse ,is_button_pressed 
from detection import load_model ,perform_detection 
from OBS_UDP import OBS_UDP_Manager 
os .makedirs ("data",exist_ok =True )
logging .basicConfig (
level =logging .DEBUG ,
format ='%(asctime)s - %(name)s - %(levelname)s - %(filename)s:%(lineno)d - %(funcName)s() - %(message)s',
handlers =[
logging .FileHandler ('data/bot.log',encoding ='utf-8'),
logging .StreamHandler ()
]
)
logger =logging .getLogger (__name__ )
BUTTONS ={
0 :'Left Mouse Button',
1 :'Right Mouse Button',
2 :'Middle Mouse Button',
3 :'Side Mouse 4 Button',
4 :'Side Mouse 5 Button'
}
def threaded_silent_move (controller ,dx ,dy ):
    """Petit move-restore pour le mode Silent."""
    controller .move (dx ,dy )
    time .sleep (0.001 )
    controller .click ()
    time .sleep (0.001 )
    controller .move (-dx ,-dy )
class AimTracker :
    def __init__ (self ,app ,target_fps =80 ):
        self .app =app 
        self .normal_x_speed =float (getattr (config ,"normal_x_speed",0.5 ))
        self .normal_y_speed =float (getattr (config ,"normal_y_speed",0.5 ))
        self .normalsmooth =float (getattr (config ,"normalsmooth",10 ))
        self .normalsmoothfov =float (getattr (config ,"normalsmoothfov",10 ))
        self .mouse_dpi =float (getattr (config ,"mouse_dpi",800 ))
        self .fovsize =float (getattr (config ,"fovsize",300 ))
        self .tbfovsize =float (getattr (config ,"tbfovsize",70 ))
        self .tbdelay =float (getattr (config ,"tbdelay",0.08 ))
        self .last_tb_click_time =0.0 
        self .in_game_sens =float (getattr (config ,"in_game_sens",7 ))
        self .color =getattr (config ,"color","yellow")
        self .mode =getattr (config ,"mode","Normal")
        self .selected_mouse_button =getattr (config ,"selected_mouse_button",3 ),
        self .selected_tb_btn =getattr (config ,"selected_tb_btn",3 )
        self .max_speed =float (getattr (config ,"max_speed",1000.0 ))
        self .y_offset =float (getattr (config ,"y_offset",0 ))
        self .enableaimbezier =getattr (config ,"enableaimbezier",False )
        self .aimbot_x_multiplier =float (getattr (config ,"aimbot_x_multiplier",1.0 ))
        self .aimbot_y_multiplier =float (getattr (config ,"aimbot_y_multiplier",1.0 ))
        self .aimbot_bezier_strength =float (getattr (config ,"aimbot_bezier_strength",1.0 ))
        self .aimbot_mouse_delay =float (getattr (config ,"aimbot_mouse_delay",5.0 ))
        self .flick_strength =float (getattr (config ,"flick_strength",1.0 ))
        self .enableflick =getattr (config ,"enableflick",False )
        self .enablebezier =getattr (config ,"enablebezier",False )
        self .enableflicktb =getattr (config ,"enableflicktb",False )
        self .last_flick_time =0.0 
        self .flick_cooldown =float (getattr (config ,"flick_cooldown",0.1 ))
        self .silent_cooldown =float (getattr (config ,"silent_cooldown",0.1 ))
        self .last_silent_time =0.0 
        self .silent_strength =float (getattr (config ,"silent_strength",1.0 ))
        self .enablesilent =getattr (config ,"enablesilent",False )
        self .enablesilentbezier =getattr (config ,"enablesilentbezier",False )
        self .enablesilenttb =getattr (config ,"enablesilenttb",False )
        self .enableultrafast =getattr (config ,"enableultrafast",True )
        self .enableextremefast =getattr (config ,"enableextremefast",False )
        self .original_mouse_pos =None 
        self .silent_move_in_progress =False 
        self .enablewindmouse =getattr (config ,"enablewindmouse",False )
        self .windmouse_x_multiplier =float (getattr (config ,"windmouse_x_multiplier",1.0 ))
        self .windmouse_y_multiplier =float (getattr (config ,"windmouse_y_multiplier",1.0 ))
        self .windmouse_x_offset =float (getattr (config ,"windmouse_x_offset",0 ))
        self .windmouse_y_offset =float (getattr (config ,"windmouse_y_offset",0 ))
        self .windmouse_in_game_sens =float (getattr (config ,"windmouse_in_game_sens",0.5 ))
        self .windmouse_fov =float (getattr (config ,"windmouse_fov",300 ))
        self .windmouse_selected_mouse_button =getattr (config ,"windmouse_selected_mouse_button",3 )
        self .windmouse_gravity =float (getattr (config ,"windmouse_gravity",9.0 ))
        self .windmouse_wind =float (getattr (config ,"windmouse_wind",3.0 ))
        self .windmouse_max_step =float (getattr (config ,"windmouse_max_step",20 ))
        self .windmouse_friction =float (getattr (config ,"windmouse_friction",0.995 ))
        self .windmouse_reaction_time =float (getattr (config ,"windmouse_reaction_time",0.1 ))
        self .windmouse_velocity_x =0.0 
        self .windmouse_velocity_y =0.0 
        self .windmouse_wind_x =0.0 
        self .windmouse_wind_y =0.0 
        self .windmouse_last_reaction_time =0.0 
        self .controller =Mouse ()
        self .move_queue =queue .Queue (maxsize =50 )
        self ._move_thread =threading .Thread (target =self ._process_move_queue ,daemon =True )
        self ._move_thread .start ()
        self .model ,self .class_names =load_model ()
        print ("Classes:",self .class_names )
        logger .info (f"AimTracker initialized with mode: {self .mode }, target FPS: {target_fps }")
        self ._stop_event =threading .Event ()
        self ._target_fps =target_fps 
        self ._track_thread =threading .Thread (target =self ._track_loop ,daemon =True )
        self ._track_thread .start ()
    def set_target_fps (self ,fps ):
        """Update target FPS"""
        self ._target_fps =fps 
        logger .info (f"Target FPS updated to: {fps }")
    def stop (self ):
        self ._stop_event .set ()
        try :
            self ._track_thread .join (timeout =1.0 )
        except Exception :
            pass 
    def _process_move_queue (self ):
        while True :
            try :
                dx ,dy ,delay =self .move_queue .get (timeout =0.1 )
                try :
                    self .controller .move (dx ,dy )
                except Exception as e :
                    print ("[Mouse.move error]",e )
                if delay and delay >0 :
                    time .sleep (delay )
            except queue .Empty :
                time .sleep (0.001 )
                continue 
            except Exception as e :
                print (f"[Move Queue Error] {e }")
                time .sleep (0.01 )
    def _clip_movement (self ,dx ,dy ):
        clipped_dx =np .clip (dx ,-abs (self .max_speed ),abs (self .max_speed ))
        clipped_dy =np .clip (dy ,-abs (self .max_speed ),abs (self .max_speed ))
        return float (clipped_dx ),float (clipped_dy )
    def _bezier_curve (self ,start_x ,start_y ,end_x ,end_y ,steps =10 ):
        """Generate Bezier curve path points"""
        mid_x =(start_x +end_x )/2 
        mid_y =(start_y +end_y )/2 
        import random 
        offset_x =random .uniform (-20 ,20 )
        offset_y =random .uniform (-20 ,20 )
        control_x =mid_x +offset_x 
        control_y =mid_y +offset_y 
        points =[]
        for i in range (steps +1 ):
            t =i /steps 
            x =(1 -t )**2 *start_x +2 *(1 -t )*t *control_x +t **2 *end_x 
            y =(1 -t )**2 *start_y +2 *(1 -t )*t *control_y +t **2 *end_y 
            points .append ((x ,y ))
        return points 
    def _flick_to_target (self ,target_x ,target_y ,center_x ,center_y ):
        """Perform flick movement to the target"""
        now =time .time ()
        if now -self .last_flick_time <self .flick_cooldown :
            return False 
        self .last_flick_time =now 
        dx =target_x -center_x 
        dy =target_y -center_y 
        dx *=self .flick_strength 
        dy *=self .flick_strength 
        if getattr (config ,"enablebezier",False ):
            points =self ._bezier_curve (0 ,0 ,dx ,dy ,steps =5 )
            for i ,(px ,py )in enumerate (points ):
                if i >0 :
                    prev_x ,prev_y =points [i -1 ]
                    move_x =px -prev_x 
                    move_y =py -prev_y 
                    ddx ,ddy =self ._clip_movement (move_x ,move_y )
                    self .move_queue .put ((ddx ,ddy ,0.001 ))
        else :
            ddx ,ddy =self ._clip_movement (dx ,dy )
            self .move_queue .put ((ddx ,ddy ,0.001 ))
        logger .debug (f"Flick executed: target=({target_x :.1f}, {target_y :.1f}), move=({dx :.1f}, {dy :.1f})")
        return True 
    def _silent_flick_to_target (self ,target_x ,target_y ,center_x ,center_y ):
        """Perform silent flick to the target and return to the original position"""
        now =time .time ()
        if now -self .last_silent_time <self .silent_cooldown :
            return False 
        self .last_silent_time =now 
        try :
            import win32gui 
            self .original_mouse_pos =win32gui .GetCursorPos ()
            logger .debug (f"Silent mode: Recorded original mouse position: {self .original_mouse_pos }")
        except Exception as e :
            logger .error (f"Failed to get mouse position: {e }")
            self .original_mouse_pos =(0 ,0 )
        dx =target_x -center_x 
        dy =target_y -center_y 
        distance_to_target =math .hypot (dx ,dy )
        logger .debug (f"Silent mode: Distance to target: {distance_to_target :.1f} pixels")
        dx *=self .silent_strength 
        dy *=self .silent_strength 
        if getattr (config ,"enablesilentbezier",False ):
            points =self ._bezier_curve (0 ,0 ,dx ,dy ,steps =3 )
            for i ,(px ,py )in enumerate (points ):
                if i >0 :
                    prev_x ,prev_y =points [i -1 ]
                    move_x =px -prev_x 
                    move_y =py -prev_y 
                    ddx ,ddy =self ._clip_movement (move_x ,move_y )
                    self .move_queue .put ((ddx ,ddy ,0.0001 ))
        else :
            ddx ,ddy =self ._clip_movement (dx ,dy )
            self .move_queue .put ((ddx ,ddy ,0.0001 ))
        if getattr (config ,"enablesilenttb",False ):
            self .controller .click ()
        self .controller .move (-dx ,-dy )
        logger .debug (f"Silent flick executed: target=({target_x :.1f}, {target_y :.1f}), move=({dx :.1f}, {dy :.1f}), returned to original position")
        return True 
    def _ultra_fast_silent_flick (self ,target_x ,target_y ,center_x ,center_y ):
        """Ultra-fast silent mode with zero delay"""
        now =time .time ()
        if now -self .last_silent_time <self .silent_cooldown :
            return False 
        self .last_silent_time =now 
        dx =(target_x -center_x )*self .silent_strength 
        dy =(target_y -center_y )*self .silent_strength 
        ddx ,ddy =self ._clip_movement (dx ,dy )
        self .controller .move (ddx ,ddy )
        if getattr (config ,"enablesilenttb",False ):
            self .controller .click ()
        self .controller .move (-ddx ,-ddy )
        return True 
    def _extreme_fast_silent_flick (self ,target_x ,target_y ,center_x ,center_y ):
        """Extreme-speed silent mode"""
        now =time .time ()
        if now -self .last_silent_time <self .silent_cooldown :
            return False 
        self .last_silent_time =now 
        dx =int ((target_x -center_x )*self .silent_strength )
        dy =int ((target_y -center_y )*self .silent_strength )
        max_speed =int (self .max_speed )
        dx =max (-max_speed ,min (dx ,max_speed ))
        dy =max (-max_speed ,min (dy ,max_speed ))
        self .controller .move (dx ,dy )
        if getattr (config ,"enablesilenttb",False ):
            self .controller .click ()
        self .controller .move (-dx ,-dy )
        return True 
    def _silent_move_with_return (self ,dx ,dy ,distance_to_target ):
        """Silent mode movement with return"""
        try :
            logger .debug (f"Silent move: Moving {dx }, {dy } pixels, distance to target: {distance_to_target :.1f}")
            self .controller .move (dx ,dy )
            time .sleep (0.001 )
            self .controller .click ()
            time .sleep (0.001 )
            self .controller .move (-dx ,-dy )
            logger .debug (f"Silent move completed: moved to target and returned to original position")
        except Exception as e :
            logger .error (f"Silent move error: {e }")
        finally :
            self .silent_move_in_progress =False 
            self .original_mouse_pos =None 
    def _track_loop (self ):
        period =1.0 /float (self ._target_fps )
        while not self ._stop_event .is_set ():
            start =time .time ()
            try :
                self .track_once ()
            except Exception as e :
                print ("[Track error]",e )
            elapsed =time .time ()-start 
            to_sleep =period -elapsed 
            if to_sleep >0 :
                time .sleep (to_sleep )
    def _aimbot_bezier_move (self ,dx ,dy ,start_x ,start_y ,end_x ,end_y ):
        """
        Bezier-based aimbot movement implementation
        Uses a Bezier curve to generate a natural movement path
        """
        try :
            mid_x =(start_x +end_x )/2 
            mid_y =(start_y +end_y )/2 
            import random 
            bezier_strength =float (getattr (config ,"aimbot_bezier_strength",self .aimbot_bezier_strength ))
            offset_x =random .uniform (-20 ,20 )*bezier_strength 
            offset_y =random .uniform (-20 ,20 )*bezier_strength 
            control_x =mid_x +offset_x 
            control_y =mid_y +offset_y 
            steps =10 
            for i in range (steps ):
                t =i /(steps -1 )if steps >1 else 0 
                bezier_x =(1 -t )**2 *start_x +2 *(1 -t )*t *control_x +t **2 *end_x 
                bezier_y =(1 -t )**2 *start_y +2 *(1 -t )*t *control_y +t **2 *end_y 
                if i ==0 :
                    move_dx =bezier_x -start_x 
                    move_dy =bezier_y -start_y 
                else :
                    prev_t =(i -1 )/(steps -1 )if steps >1 else 0 
                    prev_x =(1 -prev_t )**2 *start_x +2 *(1 -prev_t )*prev_t *control_x +prev_t **2 *end_x 
                    prev_y =(1 -prev_t )**2 *start_y +2 *(1 -prev_t )*prev_t *control_y +prev_t **2 *end_y 
                    move_dx =bezier_x -prev_x 
                    move_dy =bezier_y -prev_y 
                move_dx ,move_dy =self ._clip_movement (move_dx ,move_dy )
                if abs (move_dx )>0.1 or abs (move_dy )>0.1 :
                    mouse_delay =float (getattr (config ,"aimbot_mouse_delay",self .aimbot_mouse_delay ))/1000.0 
                    self .move_queue .put ((move_dx ,move_dy ,mouse_delay ))
                    time .sleep (mouse_delay )
        except Exception as e :
            logger .error (f"Aimbot Bezier move error: {e }")
            mouse_delay =float (getattr (config ,"aimbot_mouse_delay",self .aimbot_mouse_delay ))/1000.0 
            self .move_queue .put ((dx ,dy ,mouse_delay ))
    def _windmouse_move (self ,target_x ,target_y ,current_x ,current_y ):
        """
        WindMouse physics implementation
        Simulates human-like mouse movement using gravity, wind, friction, and randomness
        """
        import random 
        distance =math .sqrt ((target_x -current_x )**2 +(target_y -current_y )**2 )
        current_time =time .time ()
        min_reaction_time =0.001 
        actual_reaction_time =max (self .windmouse_reaction_time ,min_reaction_time )
        if current_time -self .windmouse_last_reaction_time <actual_reaction_time :
            return 0 ,0 
        self .windmouse_last_reaction_time =current_time 
        self .windmouse_wind_x =self .windmouse_wind_x /math .sqrt (3 )+(random .random ()-0.5 )*self .windmouse_wind *2 
        self .windmouse_wind_y =self .windmouse_wind_y /math .sqrt (3 )+(random .random ()-0.5 )*self .windmouse_wind *2 
        if distance >1 :
            gravity_x =self .windmouse_gravity *(target_x -current_x )/distance 
            gravity_y =self .windmouse_gravity *(target_y -current_y )/distance 
        else :
            gravity_x =gravity_y =0 
        self .windmouse_velocity_x +=self .windmouse_wind_x +gravity_x 
        self .windmouse_velocity_y +=self .windmouse_wind_y +gravity_y 
        self .windmouse_velocity_x *=self .windmouse_friction 
        self .windmouse_velocity_y *=self .windmouse_friction 
        step_size =math .sqrt (self .windmouse_velocity_x **2 +self .windmouse_velocity_y **2 )
        if step_size >self .windmouse_max_step :
            scale =self .windmouse_max_step /step_size 
            self .windmouse_velocity_x *=scale 
            self .windmouse_velocity_y *=scale 
        final_dx =(self .windmouse_velocity_x *self .windmouse_x_multiplier +self .windmouse_x_offset )*2.0 
        final_dy =(self .windmouse_velocity_y *self .windmouse_y_multiplier +self .windmouse_y_offset )*2.0 
        windmouse_sens =self .windmouse_in_game_sens 
        cm_per_rev_base =54.54 
        cm_per_rev =cm_per_rev_base /max (windmouse_sens ,0.01 )
        count_per_cm =self .mouse_dpi /2.54 
        deg_per_count =360.0 /(cm_per_rev *count_per_cm )
        final_dx *=deg_per_count 
        final_dy *=deg_per_count 
        if abs (final_dx )<0.6 and final_dx !=0 :
            final_dx =0.6 if final_dx >0 else -0.6 
        if abs (final_dy )<0.6 and final_dy !=0 :
            final_dy =0.6 if final_dy >0 else -0.6 
        final_dx ,final_dy =self ._clip_movement (final_dx ,final_dy )
        return final_dx ,final_dy 
    def _draw_fovs (self ,img ,frame ):
        center_x =int (frame .xres /2 )
        center_y =int (frame .yres /2 )
        if getattr (config ,"enableaim",False ):
            cv2 .circle (img ,(center_x ,center_y ),int (getattr (config ,"fovsize",self .fovsize )),(255 ,255 ,255 ),2 )
            cv2 .circle (img ,(center_x ,center_y ),int (getattr (config ,"normalsmoothfov",self .normalsmoothfov )),(51 ,255 ,255 ),2 )
        if getattr (config ,"enabletb",False ):
            cv2 .circle (img ,(center_x ,center_y ),int (getattr (config ,"tbfovsize",self .tbfovsize )),(255 ,255 ,255 ),2 )
        if getattr (config ,"enablewindmouse",False ):
            cv2 .circle (img ,(center_x ,center_y ),int (getattr (config ,"windmouse_fov",self .windmouse_fov )),(0 ,255 ,0 ),2 )
    def track_once (self ):
        if not getattr (self .app ,"connected",False ):
            return 
        if self .app .connection_type =="NDI":
            try :
                self .app .receiver .frame_sync .capture_video ()
            except Exception :
                return 
            frame =self .app .video_frame 
            if frame is None or getattr (frame ,"xres",0 )==0 or getattr (frame ,"yres",0 )==0 :
                return 
            try :
                img =np .array (frame ,dtype =np .uint8 ).reshape ((frame .yres ,frame .xres ,4 ))
            except Exception :
                return 
            bgr_img =img [:,:,[2 ,1 ,0 ]].copy ()
        elif self .app .connection_type =="UDP":
            if not hasattr (self ,'targets')or not self .targets :
                return 
            return 
        else :
            return 
        try :
            detection_results ,mask =perform_detection (self .model ,bgr_img )
            cv2 .imshow ("MASK",mask )
            cv2 .waitKey (1 )
        except Exception as e :
            print ("[perform_detection error]",e )
            detection_results =[]
        targets =[]
        if detection_results :
            for det in detection_results :
                try :
                    x ,y ,w ,h =det ['bbox']
                    conf =det .get ('confidence',1.0 )
                    x1 ,y1 =int (x ),int (y )
                    x2 ,y2 =int (x +w ),int (y +h )
                    y1 *=1.03 
                    self ._draw_body (bgr_img ,x1 ,y1 ,x2 ,y2 ,conf )
                    head_positions =self ._estimate_head_positions (x1 ,y1 ,x2 ,y2 ,bgr_img )
                    for head_cx ,head_cy ,bbox in head_positions :
                        self ._draw_head_bbox (bgr_img ,head_cx ,head_cy )
                        d =math .hypot (head_cx -frame .xres /2.0 ,head_cy -frame .yres /2.0 )
                        targets .append ((head_cx ,head_cy ,d ))
                except Exception as e :
                    print ("Error in _estimate_head_positions:",e )
        try :
            self ._draw_fovs (bgr_img ,frame )
        except Exception :
            pass 
        try :
            self ._aim_and_move (targets ,frame ,bgr_img )
        except Exception as e :
            print ("[Aim error]",e )
        try :
            cv2 .imshow ("Detection",bgr_img )
            cv2 .waitKey (1 )
        except Exception :
            pass 
    def _draw_head_bbox (self ,img ,headx ,heady ):
        cv2 .circle (img ,(int (headx ),int (heady )),2 ,(0 ,0 ,255 ),-1 )
    def _estimate_head_positions (self ,x1 ,y1 ,x2 ,y2 ,img ):
        offsetY =getattr (config ,'offsetY',0 )
        offsetX =getattr (config ,'offsetX',0 )
        width =x2 -x1 
        height =y2 -y1 
        top_crop_factor =0.10 
        side_crop_factor =0.10 
        effective_y1 =y1 +height *top_crop_factor 
        effective_height =height *(1 -top_crop_factor )
        effective_x1 =x1 +width *side_crop_factor 
        effective_x2 =x2 -width *side_crop_factor 
        effective_width =effective_x2 -effective_x1 
        center_x =(effective_x1 +effective_x2 )/2 
        headx_base =center_x +effective_width *(offsetX /100 )
        heady_base =effective_y1 +effective_height *(offsetY /100 )
        pixel_marginx =40 
        pixel_marginy =10 
        x1_roi =int (max (headx_base -pixel_marginx ,0 ))
        y1_roi =int (max (heady_base -pixel_marginy ,0 ))
        x2_roi =int (min (headx_base +pixel_marginx ,img .shape [1 ]))
        y2_roi =int (min (heady_base +pixel_marginy ,img .shape [0 ]))
        roi =img [y1_roi :y2_roi ,x1_roi :x2_roi ]
        cv2 .rectangle (img ,(x1_roi ,y1_roi ),(x2_roi ,y2_roi ),(0 ,0 ,255 ),2 )
        results =[]
        detections =[]
        try :
            detections ,mask =perform_detection (self .model ,roi )
        except Exception as e :
            print ("[perform_detection ROI error]",e )
        if not detections :
            results .append ((headx_base ,heady_base ,(x1_roi ,y1_roi ,x2_roi ,y2_roi )))
        else :
            for det in detections :
                x ,y ,w ,h =det ["bbox"]
                cv2 .rectangle (img ,(x1_roi +x ,y1_roi +y ),(x1_roi +x +w ,y1_roi +y +h ),(0 ,255 ,0 ),2 )
                headx_det =x1_roi +x +w /2 
                heady_det =y1_roi +y +h /2 
                headx_det +=effective_width *(offsetX /100 )
                heady_det +=effective_height *(offsetY /100 )
                results .append ((headx_det ,heady_det ,(x1_roi +x ,y1_roi +y ,w ,h )))
        return results 
    def _draw_body (self ,img ,x1 ,y1 ,x2 ,y2 ,conf ):
        cv2 .rectangle (img ,(int (x1 ),int (y1 )),(int (x2 ),int (y2 )),(255 ,0 ,0 ),2 )
        cv2 .putText (img ,f"Body {conf :.2f}",(int (x1 ),int (y1 )-6 ),cv2 .FONT_HERSHEY_SIMPLEX ,0.6 ,(255 ,0 ,0 ),2 )
    def _aim_and_move (self ,targets ,frame ,img ):
        aim_enabled =getattr (config ,"enableaim",False )
        selected_btn =getattr (config ,"selected_mouse_button",None )
        center_x =frame .xres /2.0 
        center_y =frame .yres /2.0 
        if not targets :
            cx ,cy ,distance_to_center =center_x ,center_y ,float ("inf")
        else :
            best_target =min (targets ,key =lambda t :t [2 ])
            cx ,cy ,_ =best_target 
            distance_to_center =math .hypot (cx -center_x ,cy -center_y )
            if distance_to_center >float (getattr (config ,'fovsize',self .fovsize )):
                return 
        dx =cx -center_x 
        dy =cy -center_y +self .y_offset 
        sens =float (getattr (config ,"in_game_sens",self .in_game_sens ))
        dpi =float (getattr (config ,"mouse_dpi",self .mouse_dpi ))
        cm_per_rev_base =54.54 
        cm_per_rev =cm_per_rev_base /max (sens ,0.01 )
        count_per_cm =dpi /2.54 
        deg_per_count =360.0 /(cm_per_rev *count_per_cm )
        ndx =dx *deg_per_count 
        ndy =dy *deg_per_count 
        mode =getattr (config ,"mode","Normal")
        windmouse_enabled =getattr (config ,"enablewindmouse",False )
        windmouse_btn =getattr (config ,"windmouse_selected_mouse_button",None )
        if windmouse_enabled and windmouse_btn is not None and is_button_pressed (windmouse_btn )and targets :
            try :
                if distance_to_center <float (getattr (config ,"windmouse_fov",self .windmouse_fov )):
                    windmouse_dx ,windmouse_dy =self ._windmouse_move (cx ,cy ,center_x ,center_y )
                    if windmouse_dx !=0 or windmouse_dy !=0 :
                        self .move_queue .put ((windmouse_dx ,windmouse_dy ,0.001 ))
                        logger .debug (f"WindMouse move: dx={windmouse_dx :.2f}, dy={windmouse_dy :.2f}")
            except Exception as e :
                logger .error (f"WindMouse mode error: {e }")
        elif mode =="Normal":
            try :
                flick_enabled =getattr (config ,"enableflick",False )
                if flick_enabled and aim_enabled and selected_btn is not None and is_button_pressed (selected_btn )and targets :
                    if self ._flick_to_target (cx ,cy ,center_x ,center_y ):
                        if getattr (config ,"enableflicktb",False ):
                            time .sleep (0.01 )
                            self .controller .click ()
                            logger .debug ("Flick triggerbot activated")
                        return 
                if aim_enabled and selected_btn is not None and is_button_pressed (selected_btn )and targets :
                    if distance_to_center <float (getattr (config ,"normalsmoothfov",self .normalsmoothfov )):
                        ndx *=float (getattr (config ,"normal_x_speed",self .normal_x_speed ))/max (float (getattr (config ,"normalsmooth",self .normalsmooth )),0.01 )
                        ndy *=float (getattr (config ,"normal_y_speed",self .normal_y_speed ))/max (float (getattr (config ,"normalsmooth",self .normalsmooth )),0.01 )
                    else :
                        ndx *=float (getattr (config ,"normal_x_speed",self .normal_x_speed ))
                        ndy *=float (getattr (config ,"normal_y_speed",self .normal_y_speed ))
                    ndx *=float (getattr (config ,"aimbot_x_multiplier",self .aimbot_x_multiplier ))
                    ndy *=float (getattr (config ,"aimbot_y_multiplier",self .aimbot_y_multiplier ))
                    ddx ,ddy =self ._clip_movement (ndx ,ndy )
                    if getattr (config ,"enableaimbezier",False ):
                        self ._aimbot_bezier_move (ddx ,ddy ,center_x ,center_y ,cx ,cy )
                    else :
                        mouse_delay =float (getattr (config ,"aimbot_mouse_delay",self .aimbot_mouse_delay ))/1000.0 
                        self .move_queue .put ((ddx ,ddy ,mouse_delay ))
            except Exception :
                pass 
            try :
                if getattr (config ,"enabletb",False )and is_button_pressed (getattr (config ,"selected_tb_btn",None ))or is_button_pressed (getattr (config ,"selected_2_tb",None )):
                    cx0 ,cy0 =int (frame .xres //2 ),int (frame .yres //2 )
                    ROI_SIZE =5 
                    x1 ,y1 =max (cx0 -ROI_SIZE ,0 ),max (cy0 -ROI_SIZE ,0 )
                    x2 ,y2 =min (cx0 +ROI_SIZE ,img .shape [1 ]),min (cy0 +ROI_SIZE ,img .shape [0 ])
                    roi =img [y1 :y2 ,x1 :x2 ]
                    if roi .size ==0 :
                        return 
                    hsv =cv2 .cvtColor (roi ,cv2 .COLOR_BGR2HSV )
                    HSV_UPPER =self .model [1 ]
                    HSV_LOWER =self .model [0 ]
                    mask =cv2 .inRange (hsv ,HSV_LOWER ,HSV_UPPER )
                    detected =cv2 .countNonZero (mask )>0 
                    cv2 .imshow ("ROI",roi )
                    cv2 .imshow ("Mask",mask )
                    cv2 .waitKey (1 )
                    if detected :
                        cv2 .putText (img ,"PURPLE DETECTED",(10 ,30 ),
                        cv2 .FONT_HERSHEY_SIMPLEX ,1 ,(0 ,0 ,255 ),2 )
                        now =time .time ()
                        if now -self .last_tb_click_time >=float (getattr (config ,"tbdelay",self .tbdelay )):
                            self .controller .click ()
                            self .last_tb_click_time =now 
            except Exception as e :
                print ("[Triggerbot error]",e )
        elif mode =="V2aim":
            try :
                flick_enabled =getattr (config ,"enableflick",False )
                if flick_enabled and aim_enabled and selected_btn is not None and is_button_pressed (selected_btn )and targets :
                    if self ._flick_to_target (cx ,cy ,center_x ,center_y ):
                        if getattr (config ,"enableflicktb",False ):
                            time .sleep (0.01 )
                            self .controller .click ()
                            logger .debug ("V2aim Flick triggerbot activated")
                        return 
                if aim_enabled and selected_btn is not None and is_button_pressed (selected_btn )and targets :
                    if distance_to_center <float (getattr (config ,"normalsmoothfov",self .normalsmoothfov )):
                        smoothing_factor =max (float (getattr (config ,"normalsmooth",self .normalsmooth )),0.01 )
                        ndx *=float (getattr (config ,"normal_x_speed",self .normal_x_speed ))/(smoothing_factor *1.2 )
                        ndy *=float (getattr (config ,"normal_y_speed",self .normal_y_speed ))/(smoothing_factor *1.2 )
                    else :
                        ndx *=float (getattr (config ,"normal_x_speed",self .normal_x_speed ))*0.9 
                        ndy *=float (getattr (config ,"normal_y_speed",self .normal_y_speed ))*0.9 
                    ddx ,ddy =self ._clip_movement (ndx ,ndy )
                    self .move_queue .put ((ddx ,ddy ,0.003 ))
                    logger .debug (f"V2aim: Moving to target at ({cx :.1f}, {cy :.1f}), distance: {distance_to_center :.1f}")
            except Exception as e :
                logger .error (f"V2aim error: {e }")
            try :
                if getattr (config ,"enabletb",False )and is_button_pressed (getattr (config ,"selected_tb_btn",None ))or is_button_pressed (getattr (config ,"selected_2_tb",None )):
                    cx0 ,cy0 =int (frame .xres //2 ),int (frame .yres //2 )
                    ROI_SIZE =5 
                    x1 ,y1 =max (cx0 -ROI_SIZE ,0 ),max (cy0 -ROI_SIZE ,0 )
                    x2 ,y2 =min (cx0 +ROI_SIZE ,img .shape [1 ]),min (cy0 +ROI_SIZE ,img .shape [0 ])
                    roi =img [y1 :y2 ,x1 :x2 ]
                    if roi .size ==0 :
                        return 
                    hsv =cv2 .cvtColor (roi ,cv2 .COLOR_BGR2HSV )
                    HSV_UPPER =self .model [1 ]
                    HSV_LOWER =self .model [0 ]
                    mask =cv2 .inRange (hsv ,HSV_LOWER ,HSV_UPPER )
                    detected =cv2 .countNonZero (mask )>0 
                    cv2 .imshow ("ROI",roi )
                    cv2 .imshow ("Mask",mask )
                    cv2 .waitKey (1 )
                    if detected :
                        cv2 .putText (img ,"PURPLE DETECTED",(10 ,30 ),
                        cv2 .FONT_HERSHEY_SIMPLEX ,1 ,(0 ,0 ,255 ),2 )
                        now =time .time ()
                        if now -self .last_tb_click_time >=float (getattr (config ,"tbdelay",self .tbdelay )):
                            self .controller .click ()
                            self .last_tb_click_time =now 
                            logger .debug ("V2aim: Triggerbot activated")
            except Exception as e :
                logger .error (f"V2aim triggerbot error: {e }")
        elif mode =="Flick":
            try :
                if aim_enabled and selected_btn is not None and is_button_pressed (selected_btn )and targets :
                    if self ._flick_to_target (cx ,cy ,center_x ,center_y ):
                        if getattr (config ,"enableflicktb",False ):
                            time .sleep (0.01 )
                            self .controller .click ()
                            logger .debug ("Flick mode triggerbot activated")
                        else :
                            logger .debug ("Flick mode: moved to target, continuing with normal aim")
            except Exception as e :
                logger .error (f"Flick mode error: {e }")
        elif mode =="Silent":
            try :
                silent_enabled =getattr (config ,"enablesilent",False )
                if silent_enabled and aim_enabled and selected_btn is not None and is_button_pressed (selected_btn )and targets :
                    if getattr (config ,"enableextremefast",False ):
                        if self ._extreme_fast_silent_flick (cx ,cy ,center_x ,center_y ):
                            pass 
                    elif getattr (config ,"enableultrafast",True ):
                        if self ._ultra_fast_silent_flick (cx ,cy ,center_x ,center_y ):
                            pass 
                    else :
                        if self ._silent_flick_to_target (cx ,cy ,center_x ,center_y ):
                            logger .debug ("Silent mode: Flick executed and returned to original position")
            except Exception as e :
                logger .error (f"Silent mode error: {e }")
class ViewerApp (ctk .CTk ):
    def __init__ (self ):
        super ().__init__ ()
        self ._accent_primary ="#a855f7"
        self ._accent_highlight ="#cdb5ff"
        self ._button_glow_data ={}
        try :
            self .attributes ("-alpha",0.0 )
        except Exception :
            pass 
        self .title ("GGP COLORBOT")
        self .geometry ("500x700")
        self ._slider_widgets ={}
        self ._checkbox_vars ={}
        self ._option_widgets ={}
        self .finder =Finder ()
        self .finder .set_change_callback (self ._on_finder_change )
        self .finder .open ()
        self .receiver =Receiver (color_format =RecvColorFormat .RGBX_RGBA ,bandwidth =RecvBandwidth .highest )
        self .video_frame =VideoFrameSync ()
        self .audio_frame =AudioFrameSync ()
        self .receiver .frame_sync .set_video_frame (self .video_frame )
        self .receiver .frame_sync .set_audio_frame (self .audio_frame )
        self .udp_manager =OBS_UDP_Manager ()
        self .udp_receiver =None 
        self .udp_ip ="192.168.0.1"
        self .udp_port =1234 
        self .udp_target_fps =60 
        self .connected =False 
        self .connection_type ="NDI"
        self .appearance_mode ="Dark"
        self .ndi_sources =[]
        self .selected_source =None 
        self .source_queue =queue .Queue ()
        self .after (100 ,self ._process_source_updates )
        self .title_bar =ctk .CTkFrame (self ,height =30 ,corner_radius =0 )
        self .title_bar .pack (fill ="x",side ="top")
        self .title_label =ctk .CTkLabel (self .title_bar ,text ="GGP CB",anchor ="w")
        self .title_label .pack (side ="left",padx =10 )
        self .close_btn =ctk .CTkButton (self .title_bar ,text ="X",width =25 ,command =self .destroy )
        self .close_btn .pack (side ="right",padx =2 )
        self ._register_button_glow (self .close_btn )
        self ._title_pulse_phase =0.0 
        self ._animate_title_label ()
        self .title_bar .bind ("<Button-1>",self .start_move )
        self .title_bar .bind ("<B1-Motion>",self .do_move )
        self .tracker =AimTracker (app =self ,target_fps =getattr (config ,"target_fps",80 ))
        self .tabview =ctk .CTkTabview (self )
        self .tabview .pack (expand =True ,fill ="both",padx =20 ,pady =20 )
        self .tab_general =self .tabview .add ("General")
        self .tab_aimbot =self .tabview .add ("Aim Assist")
        self .tab_windmouse =self .tabview .add ("WindMouse")
        self .tab_tb =self .tabview .add ("Triggerbot")
        self .tab_config =self .tabview .add ("Config")
        self ._build_general_tab ()
        self ._build_aimbot_tab ()
        self ._build_windmouse_tab ()
        self ._build_tb_tab ()
        self ._build_config_tab ()
        self .after (500 ,self ._update_connection_status_loop )
        self ._load_initial_config ()
        try :
            self ._fade_in ()
        except Exception :
            pass 

    def _fade_in (self ):
        try :
            a =float (self .attributes ("-alpha"))
            if a <1.0 :
                a =min (1.0 ,a +0.06 )
                self .attributes ("-alpha",a )
                self .after (16 ,self ._fade_in )
        except Exception :
            pass 
    def _register_slider (self ,key ,slider ,label ,vmin ,vmax ,is_float ):
        self ._slider_widgets [key ]={"slider":slider ,"label":label ,"min":vmin ,"max":vmax ,"is_float":is_float }
    def _load_initial_config (self ):
        try :
            import json ,os 
            from detection import reload_model 
            if os .path .exists ("configs/default.json"):
                with open ("configs/default.json","r")as f :
                    data =json .load (f )
                self ._apply_settings (data )
            else :
                print ("doesn't exist")
        except Exception as e :
            print ("Impossible de charger la config initiale:",e )
    def _set_slider_value (self ,key ,value ):
        if key not in self ._slider_widgets :
            return 
        w =self ._slider_widgets [key ]
        vmin ,vmax =w ["min"],w ["max"]
        is_float =w ["is_float"]
        try :
            v =float (value )if is_float else int (round (float (value )))
        except Exception :
            return 
        v =max (vmin ,min (v ,vmax ))
        w ["slider"].set (v )
        txt =f"{key .replace ('_',' ').title ()}: {v :.2f}"if is_float else f"{key .replace ('_',' ').title ()}: {int (v )}"
        current =w ["label"].cget ("text")
        prefix =current .split (":")[0 ]if ":"in current else txt .split (":")[0 ]
        w ["label"].configure (text =f"{prefix }: {v :.2f}"if is_float else f"{prefix }: {int (v )}")
    def _set_checkbox_value (self ,key ,value_bool ):
        var =self ._checkbox_vars .get (key )
        if var is not None :
            var .set (bool (value_bool ))
    def _set_option_value (self ,key ,value_str ):
        menu =self ._option_widgets .get (key )
        if menu is not None and value_str is not None :
            menu .set (str (value_str ))
    def _set_btn_option_value (self ,key ,value_str ):
        menu =self ._option_widgets .get (key )
        if menu is not None and value_str is not None :
            menu .set (str (value_str ))
    def _build_config_tab (self ):
        os .makedirs ("configs",exist_ok =True )
        ctk .CTkLabel (self .tab_config ,text ="Choose a config:").pack (pady =5 ,anchor ="w")
        self .config_option =ctk .CTkOptionMenu (self .tab_config ,values =[],command =self ._on_config_selected )
        self .config_option .pack (pady =5 ,fill ="x")
        save_btn =ctk .CTkButton (self .tab_config ,text ="Save",command =self ._save_config )
        save_btn .pack (pady =10 ,fill ="x")
        self ._register_button_glow (save_btn )
        new_btn =ctk .CTkButton (self .tab_config ,text ="New Config",command =self ._save_new_config )
        new_btn .pack (pady =5 ,fill ="x")
        self ._register_button_glow (new_btn )
        load_btn =ctk .CTkButton (self .tab_config ,text ="Load Config",command =self ._load_selected_config )
        load_btn .pack (pady =5 ,fill ="x")
        self ._register_button_glow (load_btn )
        self .config_log =ctk .CTkTextbox (self .tab_config ,height =120 )
        self .config_log .pack (pady =10 ,fill ="both",expand =True )
        self ._refresh_config_list ()

    def _register_button_glow (self ,button ):
        try :
            fg =button .cget ("fg_color")
            if isinstance (fg ,str ):
                base =(fg ,fg )
            elif isinstance (fg ,(list ,tuple ))and len (fg )>=2 :
                base =(fg [0 ],fg [1 ])
            else :
                base =(self ._accent_primary ,self ._accent_primary )
            glow =(self ._blend_colors (base [0 ],self ._accent_highlight ,0.6 ),self ._blend_colors (base [1 ],self ._accent_highlight ,0.6 ))
            self ._button_glow_data [button ]={"base":base ,"glow":glow ,"t":0.0 ,"job":None ,"direction":0}
            button .bind ("<Enter>",lambda _e ,b =button :self ._start_button_glow (b ,1 ))
            button .bind ("<Leave>",lambda _e ,b =button :self ._start_button_glow (b ,-1 ))
        except Exception :
            pass 

    def _start_button_glow (self ,button ,direction ):
        data =self ._button_glow_data .get (button )
        if not data :
            return 
        data ["direction"]=direction 
        if data ["job"]:
            try :
                self .after_cancel (data ["job"])
            except Exception :
                pass 
            data ["job"]=None 
        if direction ==-1 and data ["t"]<=0.0 :
            button .configure (fg_color =data ["base"])
            return 
        data ["job"]=self .after (16 ,self ._run_button_glow ,button )

    def _run_button_glow (self ,button ):
        data =self ._button_glow_data .get (button )
        if not data :
            return 
        step =0.08 
        data ["t"]=max (0.0 ,min (1.0 ,data ["t"]+data ["direction"]*step ))
        base_dark ,base_light =data ["base"]
        glow_dark ,glow_light =data ["glow"]
        new_dark =self ._blend_colors (base_dark ,glow_dark ,data ["t"])
        new_light =self ._blend_colors (base_light ,glow_light ,data ["t"])
        button .configure (fg_color =(new_dark ,new_light ))
        if (data ["direction"]==1 and data ["t"]>=1.0 )or (data ["direction"]==-1 and data ["t"]<=0.0 ):
            if data ["direction"]==-1 and data ["t"]<=0.0 :
                button .configure (fg_color =data ["base"])
            data ["job"]=None 
            return 
        data ["job"]=self .after (16 ,self ._run_button_glow ,button )

    def _blend_colors (self ,start_hex ,end_hex ,t ):
        try :
            if start_hex in (None ,"", "transparent")or end_hex in (None ,"", "transparent"):
                return start_hex if t <0.5 else end_hex 
            r1 ,g1 ,b1 =self ._hex_to_rgb (start_hex )
            r2 ,g2 ,b2 =self ._hex_to_rgb (end_hex )
            r =int (r1 +(r2 -r1 )*t )
            g =int (g1 +(g2 -g1 )*t )
            b =int (b1 +(b2 -b1 )*t )
            return self ._rgb_to_hex ((r ,g ,b ))
        except Exception :
            return start_hex 

    def _hex_to_rgb (self ,value ):
        value =value .lstrip ('#')
        return tuple (int (value [i :i +2 ],16 )for i in (0 ,2 ,4 ))

    def _rgb_to_hex (self ,rgb ):
        return '#%02x%02x%02x'%rgb 

    def _animate_title_label (self ):
        try :
            self ._title_pulse_phase +=0.06 
        except Exception :
            self ._title_pulse_phase =0.0 
        try :
            cycle =(math .sin (self ._title_pulse_phase )+1.0 )/2.0 
            glow_color =self ._blend_colors ("#f8fafc",self ._accent_highlight ,0.4 +0.4 *cycle )
            self .title_label .configure (text_color =glow_color )
        except Exception :
            pass 
        self .after (140 ,self ._animate_title_label )
    def start_move (self ,event ):
        self ._x =event .x 
        self ._y =event .y 
    def do_move (self ,event ):
        x =self .winfo_pointerx ()-self ._x 
        y =self .winfo_pointery ()-self ._y 
        self .geometry (f"+{x }+{y }")
    def _get_current_settings (self ):
        return {
        "normal_x_speed":getattr (config ,"normal_x_speed",0.5 ),
        "normal_y_speed":getattr (config ,"normal_y_speed",0.5 ),
        "y_offset":getattr (config ,"y_offset",0 ),
        "target_fps":getattr (config ,"target_fps",80 ),
        "normalsmooth":getattr (config ,"normalsmooth",10 ),
        "normalsmoothfov":getattr (config ,"normalsmoothfov",10 ),
        "mouse_dpi":getattr (config ,"mouse_dpi",800 ),
        "fovsize":getattr (config ,"fovsize",300 ),
        "tbfovsize":getattr (config ,"tbfovsize",70 ),
        "tbdelay":getattr (config ,"tbdelay",0.08 ),
        "in_game_sens":getattr (config ,"in_game_sens",7 ),
        "color":getattr (config ,"color","yellow"),
        "mode":getattr (config ,"mode","Normal"),
        "enableaim":getattr (config ,"enableaim",False ),
        "enableaimbezier":getattr (config ,"enableaimbezier",False ),
        "aimbot_x_multiplier":getattr (config ,"aimbot_x_multiplier",1.0 ),
        "aimbot_y_multiplier":getattr (config ,"aimbot_y_multiplier",1.0 ),
        "aimbot_bezier_strength":getattr (config ,"aimbot_bezier_strength",1.0 ),
        "aimbot_mouse_delay":getattr (config ,"aimbot_mouse_delay",5.0 ),
        "enabletb":getattr (config ,"enabletb",False ),
        "selected_mouse_button":getattr (config ,"selected_mouse_button",3 ),
        "selected_tb_btn":getattr (config ,"selected_tb_btn",3 ),
        "flick_strength":getattr (config ,"flick_strength",1.0 ),
        "enableflick":getattr (config ,"enableflick",False ),
        "enablebezier":getattr (config ,"enablebezier",False ),
        "enableflicktb":getattr (config ,"enableflicktb",False ),
        "flick_cooldown":getattr (config ,"flick_cooldown",0.1 ),
        "silent_cooldown":getattr (config ,"silent_cooldown",0.1 ),
        "silent_strength":getattr (config ,"silent_strength",1.0 ),
        "enablesilent":getattr (config ,"enablesilent",False ),
        "enablesilentbezier":getattr (config ,"enablesilentbezier",False ),
        "enablesilenttb":getattr (config ,"enablesilenttb",False ),
        "enableultrafast":getattr (config ,"enableultrafast",True ),
        "enableextremefast":getattr (config ,"enableextremefast",False ),

        "enablewindmouse":getattr (config ,"enablewindmouse",False ),
        "windmouse_x_multiplier":getattr (config ,"windmouse_x_multiplier",1.0 ),
        "windmouse_y_multiplier":getattr (config ,"windmouse_y_multiplier",1.0 ),
        "windmouse_x_offset":getattr (config ,"windmouse_x_offset",0 ),
        "windmouse_y_offset":getattr (config ,"windmouse_y_offset",0 ),
        "windmouse_in_game_sens":getattr (config ,"windmouse_in_game_sens",0.5 ),
        "windmouse_fov":getattr (config ,"windmouse_fov",300 ),
        "windmouse_selected_mouse_button":getattr (config ,"windmouse_selected_mouse_button",3 ),

        "windmouse_gravity":getattr (config ,"windmouse_gravity",9.0 ),
        "windmouse_wind":getattr (config ,"windmouse_wind",3.0 ),
        "windmouse_max_step":getattr (config ,"windmouse_max_step",20 ),
        "windmouse_friction":getattr (config ,"windmouse_friction",0.995 ),
        "windmouse_reaction_time":getattr (config ,"windmouse_reaction_time",0.1 ),

        "appearance_mode":getattr (self ,"appearance_mode","Dark"),

        "connection_type":getattr (self ,"connection_type","NDI"),

        "udp_ip":getattr (self ,"udp_ip","192.168.0.1"),
        "udp_port":getattr (self ,"udp_port",1234 ),
        "udp_target_fps":getattr (self ,"udp_target_fps",60 )
        }
    def _apply_settings (self ,data ,config_name =None ):
        """
        Apply the provided settings to the global config, tracker, and UI.
        Reload the model when required.
        """
        try :
            for k ,v in data .items ():
                setattr (config ,k ,v )
            for k ,v in data .items ():
                if hasattr (self .tracker ,k ):
                    setattr (self .tracker ,k ,v )
            for k ,v in data .items ():
                if k in self ._slider_widgets :
                    self ._set_slider_value (k ,v )
            for k ,v in data .items ():
                if k in self ._checkbox_vars :
                    self ._set_checkbox_value (k ,v )
            for k ,v in data .items ():
                if k in self ._option_widgets :
                    self ._set_option_value (k ,v )
            for k ,v in data .items ():
                if k =="selected_mouse_button"or k =="selected_tb_btn":
                    if k in self ._option_widgets :
                        print (k ,v )
                        v =BUTTONS [v ]
                        print (v )
                        self ._set_btn_option_value (k ,v )
            if "connection_type"in data :
                self .connection_type =data ["connection_type"]
                if hasattr (self ,"connection_type_option"):
                    self .connection_type_option .set (data ["connection_type"])
                self ._update_connection_ui ()
            if "udp_ip"in data :
                self .udp_ip =data ["udp_ip"]
                if hasattr (self ,"udp_ip_entry"):
                    self .udp_ip_entry .delete (0 ,"end")
                    self .udp_ip_entry .insert (0 ,data ["udp_ip"])
            if "udp_port"in data :
                self .udp_port =data ["udp_port"]
                if hasattr (self ,"udp_port_entry"):
                    self .udp_port_entry .delete (0 ,"end")
                    self .udp_port_entry .insert (0 ,str (data ["udp_port"]))
            if "udp_target_fps"in data :
                self .udp_target_fps =data ["udp_target_fps"]
                if hasattr (self ,"_slider_widgets")and "udp_target_fps"in self ._slider_widgets :
                    self ._set_slider_value ("udp_target_fps",data ["udp_target_fps"])
            if "appearance_mode"in data :
                self .appearance_mode =data ["appearance_mode"]
                try :
                    ctk .set_appearance_mode (data ["appearance_mode"])
                    logger .info (f"Appearance mode loaded: {data ['appearance_mode']}")
                except Exception as e :
                    logger .error (f"Error applying appearance mode: {e }")
            from detection import reload_model 
            self .tracker .model ,self .tracker .class_names =reload_model ()
            if config_name :
                self ._log_config (f"Config '{config_name }' applied and model reloaded")
            else :
                self ._log_config ("Config applied and model reloaded")
        except Exception as e :
            self ._log_config (f"[Apply Settings Error] {e }")
    def _save_new_config (self ):
        from tkinter import simpledialog 
        name =simpledialog .askstring ("Config name","Enter the configuration name:")
        if not name :
            self ._log_config ("Save cancelled (no name provided).")
            return 
        data =self ._get_current_settings ()
        path =os .path .join ("configs",f"{name }.json")
        try :
            os .makedirs ("configs",exist_ok =True )
            with open (path ,"w")as f :
                json .dump (data ,f ,indent =4 )
            self ._refresh_config_list ()
            self .config_option .set (name )
            self ._log_config (f"New config '{name }' saved")
        except Exception as e :
            self ._log_config (f"[Save Error] {e }")
    def _load_selected_config (self ):
        """
        Load the configuration selected in the option menu.
        """
        name =self .config_option .get ()
        path =os .path .join ("configs",f"{name }.json")
        try :
            with open (path ,"r")as f :
                data =json .load (f )
            self ._apply_settings (data ,config_name =name )
            self ._log_config (f"Config '{name }' loaded")
        except Exception as e :
            self ._log_config (f"[Load Error] {e }")
    def _refresh_config_list (self ):
        files =[f [:-5 ]for f in os .listdir ("configs")if f .endswith (".json")]
        if not files :
            files =["default"]
        current =self .config_option .get ()
        self .config_option .configure (values =files )
        if current in files :
            self .config_option .set (current )
        else :
            self .config_option .set (files [0 ])
    def _on_config_selected (self ,val ):
        self ._log_config (f"Selected config: {val }")
    def _save_config (self ):
        name =self .config_option .get ()or "default"
        data =self ._get_current_settings ()
        path =os .path .join ("configs",f"{name }.json")
        try :
            with open (path ,"w")as f :
                json .dump (data ,f ,indent =4 )
            self ._log_config (f"Config '{name }' saved")
            self ._refresh_config_list ()
        except Exception as e :
            self ._log_config (f"[Save Error] {e }")
    def _load_config (self ):
        name =self .config_option .get ()or "default"
        path =os .path .join ("configs",f"{name }.json")
        try :
            with open (path ,"r")as f :
                data =json .load (f )
            self ._apply_settings (data )
            self ._log_config (f"Config '{name }' loaded")
        except Exception as e :
            self ._log_config (f"[Load Error] {e }")
    def _log_config (self ,msg ):
        self .config_log .insert ("end",msg +"\n")
        self .config_log .see ("end")
    def _build_general_tab (self ):
        self .general_scroll =ctk .CTkScrollableFrame (self .tab_general )
        self .general_scroll .pack (fill ="both",expand =True )
        self .status_label =ctk .CTkLabel (self .general_scroll ,text ="Status: Disconnected")
        self .status_label .pack (pady =5 ,anchor ="w")
        ctk .CTkLabel (self .general_scroll ,text ="Connection Type").pack (pady =5 )
        self .connection_type_option =ctk .CTkOptionMenu (
        self .general_scroll ,
        values =["NDI","UDP"],
        command =self ._on_connection_type_selected 
        )
        self .connection_type_option .pack (pady =5 ,fill ="x")
        self ._option_widgets ["connection_type"]=self .connection_type_option 
        self .ndi_frame =ctk .CTkFrame (self .general_scroll )
        self .ndi_frame .pack (pady =5 ,fill ="x",padx =10 )
        self .source_option =ctk .CTkOptionMenu (self .ndi_frame ,values =["(searching...)"],command =self ._on_source_selected )
        self .source_option .pack (pady =5 ,fill ="x")
        self .refresh_ndi_btn =ctk .CTkButton (self .ndi_frame ,text ="Refresh NDI Sources",command =self ._refresh_sources )
        self .refresh_ndi_btn .pack (pady =5 ,fill ="x")
        self ._register_button_glow (self .refresh_ndi_btn )
        self .connect_ndi_btn =ctk .CTkButton (self .ndi_frame ,text ="Connect to Source",command =self ._connect_to_selected )
        self .connect_ndi_btn .pack (pady =5 ,fill ="x")
        self ._register_button_glow (self .connect_ndi_btn )
        self .udp_frame =ctk .CTkFrame (self .general_scroll )
        self .udp_frame .pack (pady =5 ,fill ="x",padx =10 )
        ctk .CTkLabel (self .udp_frame ,text ="UDP IP Address").pack (pady =2 )
        self .udp_ip_entry =ctk .CTkEntry (self .udp_frame ,placeholder_text ="192.168.0.1")
        self .udp_ip_entry .pack (pady =2 ,fill ="x")
        self .udp_ip_entry .insert (0 ,self .udp_ip )
        ctk .CTkLabel (self .udp_frame ,text ="UDP Port").pack (pady =2 )
        self .udp_port_entry =ctk .CTkEntry (self .udp_frame ,placeholder_text ="1234")
        self .udp_port_entry .pack (pady =2 ,fill ="x")
        self .udp_port_entry .insert (0 ,str (self .udp_port ))
        s ,l =self ._add_slider_with_label (self .udp_frame ,"UDP Target FPS",1 ,240 ,self .udp_target_fps ,self ._on_udp_fps_changed ,is_float =False )
        self ._register_slider ("udp_target_fps",s ,l ,1 ,240 ,False )
        self .refresh_udp_btn =ctk .CTkButton (self .udp_frame ,text ="Refresh UDP Sources",command =self ._refresh_udp_sources )
        self .refresh_udp_btn .pack (pady =5 ,fill ="x")
        self ._register_button_glow (self .refresh_udp_btn )
        self .connect_udp_btn =ctk .CTkButton (self .udp_frame ,text ="Connect to UDP",command =self ._connect_to_udp )
        self .connect_udp_btn .pack (pady =5 ,fill ="x")
        self ._register_button_glow (self .connect_udp_btn )
        self .performance_frame =ctk .CTkFrame (self .general_scroll )
        self .performance_frame .pack (pady =5 ,fill ="x",padx =10 )
        ctk .CTkLabel (self .performance_frame ,text ="Performance Monitoring").pack (pady =2 )
        self .fps_label =ctk .CTkLabel (self .performance_frame ,text ="FPS: 0.0")
        self .fps_label .pack (pady =2 )
        self .processing_fps_label =ctk .CTkLabel (self .performance_frame ,text ="Processing FPS: 0.0")
        self .processing_fps_label .pack (pady =2 )
        self .delay_label =ctk .CTkLabel (self .performance_frame ,text ="Delay: 0.0ms")
        self .delay_label .pack (pady =2 )
        s ,l =self ._add_slider_with_label (self .general_scroll ,"Target FPS",30 ,240 ,float (getattr (config ,"target_fps",80 )),self ._on_target_fps_changed ,is_float =False )
        self ._register_slider ("target_fps",s ,l ,30 ,240 ,False )
        ctk .CTkLabel (self .general_scroll ,text ="Appearance").pack (pady =5 )
        self .appearance_option =ctk .CTkOptionMenu (self .general_scroll ,values =["Dark","Light"],command =self ._on_appearance_selected )
        self .appearance_option .pack (pady =5 ,fill ="x")
        self ._option_widgets ["appearance_mode"]=self .appearance_option 
        ctk .CTkLabel (self .general_scroll ,text ="Mode").pack (pady =5 )
        self .mode_option =ctk .CTkOptionMenu (self .general_scroll ,values =["Normal","V2aim","Silent","Flick"],command =self ._on_mode_selected )
        self .mode_option .pack (pady =5 ,fill ="x")
        self ._option_widgets ["mode"]=self .mode_option 
        ctk .CTkLabel (self .general_scroll ,text ="Color").pack (pady =5 )
        self .color_option =ctk .CTkOptionMenu (self .general_scroll ,values =["yellow","purple"],command =self ._on_color_selected )
        self .color_option .pack (pady =5 ,fill ="x")
        self ._option_widgets ["color"]=self .color_option 
        self ._update_connection_ui ()
    def _build_aimbot_tab (self ):
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"X Speed",0.1 ,2000 ,float (getattr (config ,"normal_x_speed",0.5 )),self ._on_normal_x_speed_changed ,is_float =True )
        self ._register_slider ("normal_x_speed",s ,l ,0.1 ,2000 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Y Speed",0.1 ,2000 ,float (getattr (config ,"normal_y_speed",0.5 )),self ._on_normal_y_speed_changed ,is_float =True )
        self ._register_slider ("normal_y_speed",s ,l ,0.1 ,2000 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Y Offset",-100 ,100 ,float (getattr (config ,"y_offset",0 )),self ._on_y_offset_changed ,is_float =True )
        self ._register_slider ("y_offset",s ,l ,-100 ,100 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"In-game sens",0.1 ,2000 ,float (getattr (config ,"in_game_sens",7 )),self ._on_config_in_game_sens_changed ,is_float =True )
        self ._register_slider ("in_game_sens",s ,l ,0.1 ,2000 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Smoothing",1 ,30 ,float (getattr (config ,"normalsmooth",10 )),self ._on_config_normal_smooth_changed ,is_float =True )
        self ._register_slider ("normalsmooth",s ,l ,1 ,30 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Smoothing FOV",1 ,30 ,float (getattr (config ,"normalsmoothfov",10 )),self ._on_config_normal_smoothfov_changed ,is_float =True )
        self ._register_slider ("normalsmoothfov",s ,l ,1 ,30 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"FOV Size",1 ,1000 ,float (getattr (config ,"fovsize",300 )),self ._on_fovsize_changed ,is_float =True )
        self ._register_slider ("fovsize",s ,l ,1 ,1000 ,True )
        self .flick_frame =ctk .CTkFrame (self .tab_aimbot )
        self .flick_frame .pack (pady =10 ,fill ="x",padx =10 )
        s ,l =self ._add_slider_with_label (self .flick_frame ,"Flick Strength",0.1 ,5.0 ,float (getattr (config ,"flick_strength",1.0 )),self ._on_flick_strength_changed ,is_float =True )
        self ._register_slider ("flick_strength",s ,l ,0.1 ,5.0 ,True )
        s ,l =self ._add_slider_with_label (self .flick_frame ,"Flick Cooldown",0.01 ,1.0 ,float (getattr (config ,"flick_cooldown",0.1 )),self ._on_flick_cooldown_changed ,is_float =True )
        self ._register_slider ("flick_cooldown",s ,l ,0.01 ,1.0 ,True )
        self .var_enableflick =tk .BooleanVar (value =getattr (config ,"enableflick",False ))
        ctk .CTkCheckBox (self .flick_frame ,text ="Enable Flick",variable =self .var_enableflick ,command =self ._on_enableflick_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enableflick"]=self .var_enableflick 
        self .var_enablebezier =tk .BooleanVar (value =getattr (config ,"enablebezier",False ))
        ctk .CTkCheckBox (self .flick_frame ,text ="Use Bezier Curve",variable =self .var_enablebezier ,command =self ._on_enablebezier_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enablebezier"]=self .var_enablebezier 
        self .var_enableflicktb =tk .BooleanVar (value =getattr (config ,"enableflicktb",False ))
        ctk .CTkCheckBox (self .flick_frame ,text ="Flick Auto Shoot",variable =self .var_enableflicktb ,command =self ._on_enableflicktb_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enableflicktb"]=self .var_enableflicktb 
        self .flick_frame .pack_forget ()
        self .silent_frame =ctk .CTkFrame (self .tab_aimbot )
        self .silent_frame .pack (pady =10 ,fill ="x",padx =10 )
        s ,l =self ._add_slider_with_label (self .silent_frame ,"Silent Strength",0.1 ,5.0 ,float (getattr (config ,"silent_strength",1.0 )),self ._on_silent_strength_changed ,is_float =True )
        self ._register_slider ("silent_strength",s ,l ,0.1 ,5.0 ,True )
        s ,l =self ._add_slider_with_label (self .silent_frame ,"Silent Cooldown",0.01 ,1.0 ,float (getattr (config ,"silent_cooldown",0.1 )),self ._on_silent_cooldown_changed ,is_float =True )
        self ._register_slider ("silent_cooldown",s ,l ,0.01 ,1.0 ,True )
        self .var_enablesilent =tk .BooleanVar (value =getattr (config ,"enablesilent",False ))
        ctk .CTkCheckBox (self .silent_frame ,text ="Enable Silent",variable =self .var_enablesilent ,command =self ._on_enablesilent_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enablesilent"]=self .var_enablesilent 
        self .var_enablesilentbezier =tk .BooleanVar (value =getattr (config ,"enablesilentbezier",False ))
        ctk .CTkCheckBox (self .silent_frame ,text ="Use Bezier Curve",variable =self .var_enablesilentbezier ,command =self ._on_enablesilentbezier_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enablesilentbezier"]=self .var_enablesilentbezier 
        self .var_enablesilenttb =tk .BooleanVar (value =getattr (config ,"enablesilenttb",False ))
        ctk .CTkCheckBox (self .silent_frame ,text ="Silent Auto Shoot",variable =self .var_enablesilenttb ,command =self ._on_enablesilenttb_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enablesilenttb"]=self .var_enablesilenttb 
        self .var_enableultrafast =tk .BooleanVar (value =getattr (config ,"enableultrafast",True ))
        ctk .CTkCheckBox (self .silent_frame ,text ="Ultra Fast Mode (No Delay)",variable =self .var_enableultrafast ,command =self ._on_enableultrafast_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enableultrafast"]=self .var_enableultrafast 
        self .var_enableextremefast =tk .BooleanVar (value =getattr (config ,"enableextremefast",False ))
        ctk .CTkCheckBox (self .silent_frame ,text ="Extreme Fast Mode (Fastest)",variable =self .var_enableextremefast ,command =self ._on_enableextremefast_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enableextremefast"]=self .var_enableextremefast 
        self .silent_frame .pack_forget ()
        self .var_enableaim =tk .BooleanVar (value =getattr (config ,"enableaim",False ))
        ctk .CTkCheckBox (self .tab_aimbot ,text ="Enable Aim",variable =self .var_enableaim ,command =self ._on_enableaim_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enableaim"]=self .var_enableaim 
        self .var_enableaimbezier =tk .BooleanVar (value =getattr (config ,"enableaimbezier",False ))
        ctk .CTkCheckBox (self .tab_aimbot ,text ="Use Bezier Curve",variable =self .var_enableaimbezier ,command =self ._on_enableaimbezier_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enableaimbezier"]=self .var_enableaimbezier 
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Aimbot X Axis Multiplier",0.1 ,5.0 ,float (getattr (config ,"aimbot_x_multiplier",1.0 )),self ._on_aimbot_x_multiplier_changed ,is_float =True )
        self ._register_slider ("aimbot_x_multiplier",s ,l ,0.1 ,5.0 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Aimbot Y Axis Multiplier",0.1 ,5.0 ,float (getattr (config ,"aimbot_y_multiplier",1.0 )),self ._on_aimbot_y_multiplier_changed ,is_float =True )
        self ._register_slider ("aimbot_y_multiplier",s ,l ,0.1 ,5.0 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Bezier Curve Strength",0.1 ,3.0 ,float (getattr (config ,"aimbot_bezier_strength",1.0 )),self ._on_aimbot_bezier_strength_changed ,is_float =True )
        self ._register_slider ("aimbot_bezier_strength",s ,l ,0.1 ,3.0 ,True )
        s ,l =self ._add_slider_with_label (self .tab_aimbot ,"Mouse Move Delay (ms)",0.1 ,20.0 ,float (getattr (config ,"aimbot_mouse_delay",5.0 )),self ._on_aimbot_mouse_delay_changed ,is_float =True )
        self ._register_slider ("aimbot_mouse_delay",s ,l ,0.1 ,20.0 ,True )
        ctk .CTkLabel (self .tab_aimbot ,text ="Aimbot Button").pack (pady =5 ,anchor ="w")
        self .aimbot_button_option =ctk .CTkOptionMenu (
        self .tab_aimbot ,
        values =list (BUTTONS .values ()),
        command =self ._on_aimbot_button_selected 
        )
        self .aimbot_button_option .pack (pady =5 ,fill ="x")
        self ._option_widgets ["selected_mouse_button"]=self .aimbot_button_option 
    def _build_windmouse_tab (self ):
        self .var_enablewindmouse =tk .BooleanVar (value =getattr (config ,"enablewindmouse",False ))
        ctk .CTkCheckBox (self .tab_windmouse ,text ="Enable WindMouse",variable =self .var_enablewindmouse ,command =self ._on_enablewindmouse_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enablewindmouse"]=self .var_enablewindmouse 
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"X Axis Multiplier",0.1 ,5.0 ,float (getattr (config ,"windmouse_x_multiplier",1.0 )),self ._on_windmouse_x_multiplier_changed ,is_float =True )
        self ._register_slider ("windmouse_x_multiplier",s ,l ,0.1 ,5.0 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Y Axis Multiplier",0.1 ,5.0 ,float (getattr (config ,"windmouse_y_multiplier",1.0 )),self ._on_windmouse_y_multiplier_changed ,is_float =True )
        self ._register_slider ("windmouse_y_multiplier",s ,l ,0.1 ,5.0 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Aim X Offset",-50 ,50 ,float (getattr (config ,"windmouse_x_offset",0 )),self ._on_windmouse_x_offset_changed ,is_float =True )
        self ._register_slider ("windmouse_x_offset",s ,l ,-50 ,50 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Y Offset",-50 ,50 ,float (getattr (config ,"windmouse_y_offset",0 )),self ._on_windmouse_y_offset_changed ,is_float =True )
        self ._register_slider ("windmouse_y_offset",s ,l ,-50 ,50 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"In-game sens",0.01 ,10 ,float (getattr (config ,"windmouse_in_game_sens",0.5 )),self ._on_windmouse_in_game_sens_changed ,is_float =True )
        self ._register_slider ("windmouse_in_game_sens",s ,l ,0.01 ,10 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"FOV",1 ,1000 ,float (getattr (config ,"windmouse_fov",300 )),self ._on_windmouse_fov_changed ,is_float =True )
        self ._register_slider ("windmouse_fov",s ,l ,1 ,1000 ,True )
        ctk .CTkLabel (self .tab_windmouse ,text ="WindMouse Physics",font =ctk .CTkFont (size =14 ,weight ="bold")).pack (pady =(10 ,5 ),anchor ="w")
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Gravity",1.0 ,20.0 ,float (getattr (config ,"windmouse_gravity",9.0 )),self ._on_windmouse_gravity_changed ,is_float =True )
        self ._register_slider ("windmouse_gravity",s ,l ,1.0 ,20.0 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Wind",1.0 ,20.0 ,float (getattr (config ,"windmouse_wind",3.0 )),self ._on_windmouse_wind_changed ,is_float =True )
        self ._register_slider ("windmouse_wind",s ,l ,1.0 ,20.0 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Max Step",5 ,50 ,float (getattr (config ,"windmouse_max_step",20 )),self ._on_windmouse_max_step_changed ,is_float =True )
        self ._register_slider ("windmouse_max_step",s ,l ,5 ,50 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Friction",0.95 ,0.999 ,float (getattr (config ,"windmouse_friction",0.995 )),self ._on_windmouse_friction_changed ,is_float =True )
        self ._register_slider ("windmouse_friction",s ,l ,0.95 ,0.999 ,True )
        s ,l =self ._add_slider_with_label (self .tab_windmouse ,"Reaction Time",0.01 ,0.3 ,float (getattr (config ,"windmouse_reaction_time",0.1 )),self ._on_windmouse_reaction_time_changed ,is_float =True )
        self ._register_slider ("windmouse_reaction_time",s ,l ,0.01 ,0.3 ,True )
        ctk .CTkLabel (self .tab_windmouse ,text ="WindMouse Button").pack (pady =5 ,anchor ="w")
        self .windmouse_button_option =ctk .CTkOptionMenu (
        self .tab_windmouse ,
        values =list (BUTTONS .values ()),
        command =self ._on_windmouse_button_selected 
        )
        self .windmouse_button_option .pack (pady =5 ,fill ="x")
        self ._option_widgets ["windmouse_selected_mouse_button"]=self .windmouse_button_option 
    def _build_tb_tab (self ):
        s ,l =self ._add_slider_with_label (self .tab_tb ,"TB FOV Size",1 ,300 ,float (getattr (config ,"tbfovsize",70 )),self ._on_tbfovsize_changed ,is_float =True )
        self ._register_slider ("tbfovsize",s ,l ,1 ,300 ,True )
        s ,l =self ._add_slider_with_label (self .tab_tb ,"TB Delay",0.0 ,1.0 ,float (getattr (config ,"tbdelay",0.08 )),self ._on_tbdelay_changed ,is_float =True )
        self ._register_slider ("tbdelay",s ,l ,0.0 ,1.0 ,True )
        self .var_enabletb =tk .BooleanVar (value =getattr (config ,"enabletb",False ))
        ctk .CTkCheckBox (self .tab_tb ,text ="Enable TB",variable =self .var_enabletb ,command =self ._on_enabletb_changed ).pack (pady =6 ,anchor ="w")
        self ._checkbox_vars ["enabletb"]=self .var_enabletb 
        ctk .CTkLabel (self .tab_tb ,text ="Triggerbot Button").pack (pady =5 ,anchor ="w")
        self .tb_button_option =ctk .CTkOptionMenu (
        self .tab_tb ,
        values =list (BUTTONS .values ()),
        command =self ._on_tb_button_selected 
        )
        self .tb_button_option .pack (pady =5 ,fill ="x")
        self ._option_widgets ["selected_tb_btn"]=self .tb_button_option 
    def _add_slider_with_label (self ,parent ,text ,min_val ,max_val ,init_val ,command ,is_float =False ):
        frame =ctk .CTkFrame (parent )
        frame .pack (padx =12 ,pady =6 ,fill ="x")
        label =ctk .CTkLabel (frame ,text =f"{text }: {init_val :.2f}"if is_float else f"{text }: {init_val }")
        label .pack (side ="left")
        steps =100 if is_float else max (1 ,int (max_val -min_val ))
        slider =ctk .CTkSlider (frame ,from_ =min_val ,to =max_val ,number_of_steps =steps ,
        command =lambda v :self ._slider_callback (v ,label ,text ,command ,is_float ))
        slider .set (init_val )
        slider .pack (side ="right",fill ="x",expand =True )
        return slider ,label 
    def _slider_callback (self ,value ,label ,text ,command ,is_float ):
        val =float (value )if is_float else int (round (value ))
        label .configure (text =f"{text }: {val :.2f}"if is_float else f"{text }: {val }")
        command (val )
    def _on_normal_x_speed_changed (self ,val ):
        config .normal_x_speed =val 
        self .tracker .normal_x_speed =val 
    def _on_normal_y_speed_changed (self ,val ):
        config .normal_y_speed =val 
        self .tracker .normal_y_speed =val 
    def _on_y_offset_changed (self ,val ):
        config .y_offset =val 
        self .tracker .y_offset =val 
    def _on_target_fps_changed (self ,val ):
        config .target_fps =val 
        self .tracker .set_target_fps (val )
    def _on_config_in_game_sens_changed (self ,val ):
        config .in_game_sens =val 
        self .tracker .in_game_sens =val 
    def _on_config_normal_smooth_changed (self ,val ):
        config .normalsmooth =val 
        self .tracker .normalsmooth =val 
    def _on_config_normal_smoothfov_changed (self ,val ):
        config .normalsmoothfov =val 
        self .tracker .normalsmoothfov =val 
    def _on_aimbot_button_selected (self ,val ):
        for key ,name in BUTTONS .items ():
            if name ==val :
                config .selected_mouse_button =key 
                break 
        self ._log_config (f"Aimbot button set to {val } ({key })")
    def _on_tb_button_selected (self ,val ):
        for key ,name in BUTTONS .items ():
            if name ==val :
                config .selected_tb_btn =key 
                break 
        self ._log_config (f"Triggerbot button set to {val } ({key })")
    def _on_windmouse_button_selected (self ,val ):
        for key ,name in BUTTONS .items ():
            if name ==val :
                config .windmouse_selected_mouse_button =key 
                self .tracker .windmouse_selected_mouse_button =key 
                break 
        self ._log_config (f"WindMouse button set to {val } ({key })")
    def _on_fovsize_changed (self ,val ):
        config .fovsize =val 
        self .tracker .fovsize =val 
    def _on_tbdelay_changed (self ,val ):
        config .tbdelay =val 
        self .tracker .tbdelay =val 
    def _on_tbfovsize_changed (self ,val ):
        config .tbfovsize =val 
        self .tracker .tbfovsize =val 
    def _on_enableaim_changed (self ):
        config .enableaim =self .var_enableaim .get ()
    def _on_enableaimbezier_changed (self ):
        """Handle Aimbot Bezier Curve enable/disable"""
        config .enableaimbezier =self .var_enableaimbezier .get ()
        self .tracker .enableaimbezier =config .enableaimbezier 
        self ._log_config (f"Aimbot Bezier Curve {'enabled'if config .enableaimbezier else 'disabled'}")
    def _on_aimbot_x_multiplier_changed (self ,val ):
        """Handle changes to the aimbot X axis multiplier"""
        config .aimbot_x_multiplier =val 
        self .tracker .aimbot_x_multiplier =val 
        self ._log_config (f"Aimbot X axis multiplier set to {val }")
    def _on_aimbot_y_multiplier_changed (self ,val ):
        """Handle changes to the aimbot Y axis multiplier"""
        config .aimbot_y_multiplier =val 
        self .tracker .aimbot_y_multiplier =val 
        self ._log_config (f"Aimbot Y axis multiplier set to {val }")
    def _on_aimbot_bezier_strength_changed (self ,val ):
        """Handle changes to the aimbot Bezier strength"""
        config .aimbot_bezier_strength =val 
        self .tracker .aimbot_bezier_strength =val 
        self ._log_config (f"Aimbot Bezier strength set to {val }")
    def _on_aimbot_mouse_delay_changed (self ,val ):
        """Handle changes to the aimbot mouse delay"""
        config .aimbot_mouse_delay =val 
        self .tracker .aimbot_mouse_delay =val 
        self ._log_config (f"Aimbot mouse delay set to {val }ms")
    def _on_enabletb_changed (self ):
        config .enabletb =self .var_enabletb .get ()
    def _on_flick_strength_changed (self ,val ):
        config .flick_strength =val 
        self .tracker .flick_strength =val 
    def _on_flick_cooldown_changed (self ,val ):
        config .flick_cooldown =val 
        self .tracker .flick_cooldown =val 
        logger .info (f"Flick cooldown set to: {val }s")
    def _on_silent_cooldown_changed (self ,val ):
        config .silent_cooldown =val 
        self .tracker .silent_cooldown =val 
        logger .info (f"Silent cooldown set to: {val }s")
    def _on_silent_strength_changed (self ,val ):
        config .silent_strength =val 
        self .tracker .silent_strength =val 
    def _on_enablesilent_changed (self ):
        config .enablesilent =self .var_enablesilent .get ()
        logger .info (f"Silent enabled: {config .enablesilent }")
    def _on_enablesilentbezier_changed (self ):
        config .enablesilentbezier =self .var_enablesilentbezier .get ()
        logger .info (f"Silent bezier curve enabled: {config .enablesilentbezier }")
    def _on_enablesilenttb_changed (self ):
        config .enablesilenttb =self .var_enablesilenttb .get ()
        logger .info (f"Silent auto shoot enabled: {config .enablesilenttb }")
    def _on_enableultrafast_changed (self ):
        config .enableultrafast =self .var_enableultrafast .get ()
        logger .info (f"Ultra fast mode enabled: {config .enableultrafast }")
    def _on_enableextremefast_changed (self ):
        config .enableextremefast =self .var_enableextremefast .get ()
        logger .info (f"Extreme fast mode enabled: {config .enableextremefast }")
    def _on_enableflick_changed (self ):
        config .enableflick =self .var_enableflick .get ()
        logger .info (f"Flick enabled: {config .enableflick }")
    def _on_enablebezier_changed (self ):
        config .enablebezier =self .var_enablebezier .get ()
        logger .info (f"Bezier curve enabled: {config .enablebezier }")
    def _on_enableflicktb_changed (self ):
        config .enableflicktb =self .var_enableflicktb .get ()
        logger .info (f"Flick triggerbot enabled: {config .enableflicktb }")
    def _on_source_selected (self ,val ):
        self .selected_source =val 
    def _on_appearance_selected (self ,val ):
        try :
            self .appearance_mode =val 
            ctk .set_appearance_mode (val )
            logger .info (f"Appearance mode changed to: {val }")
        except Exception as e :
            logger .error (f"Error setting appearance mode: {e }")
    def _on_color_selected (self ,val ):
        config .color =val 
        self .tracker .color =val 
    def _on_mode_selected (self ,val ):
        config .mode =val 
        self .tracker .mode =val 
        logger .info (f"Mode changed to: {val }")
        self .flick_frame .pack_forget ()
        self .silent_frame .pack_forget ()
        if val =="Flick":
            self .flick_frame .pack (pady =10 ,fill ="x",padx =10 )
        elif val =="Silent":
            self .silent_frame .pack (pady =10 ,fill ="x",padx =10 )
    def _on_connection_type_selected (self ,val ):
        """Handle connection type selection (NDI/UDP)"""
        self .connection_type =val 
        self ._update_connection_ui ()
        logger .info (f"Connection type changed to: {val }")
    def _on_udp_fps_changed (self ,val ):
        """Handle UDP target FPS change"""
        self .udp_target_fps =int (val )
        if self .udp_receiver :
            self .udp_receiver .set_target_fps (self .udp_target_fps )
        logger .info (f"UDP target FPS changed to: {self .udp_target_fps }")
    def _on_enablewindmouse_changed (self ):
        """Handle WindMouse enable/disable"""
        config .enablewindmouse =self .var_enablewindmouse .get ()
        self .tracker .enablewindmouse =config .enablewindmouse 
        self ._log_config (f"WindMouse {'enabled'if config .enablewindmouse else 'disabled'}")
    def _on_windmouse_x_multiplier_changed (self ,val ):
        """Handle changes to the WindMouse X axis multiplier"""
        config .windmouse_x_multiplier =val 
        self .tracker .windmouse_x_multiplier =val 
        self ._log_config (f"WindMouse X axis multiplier set to {val }")
    def _on_windmouse_y_multiplier_changed (self ,val ):
        """Handle changes to the WindMouse Y axis multiplier"""
        config .windmouse_y_multiplier =val 
        self .tracker .windmouse_y_multiplier =val 
        self ._log_config (f"WindMouse Y axis multiplier set to {val }")
    def _on_windmouse_x_offset_changed (self ,val ):
        """Handle changes to the WindMouse aim X offset"""
        config .windmouse_x_offset =val 
        self .tracker .windmouse_x_offset =val 
        self ._log_config (f"WindMouse aim X offset set to {val }")
    def _on_windmouse_y_offset_changed (self ,val ):
        """Handle changes to the WindMouse Y offset"""
        config .windmouse_y_offset =val 
        self .tracker .windmouse_y_offset =val 
        self ._log_config (f"WindMouse Y offset set to {val }")
    def _on_windmouse_in_game_sens_changed (self ,val ):
        """Handle WindMouse in-game sens change"""
        config .windmouse_in_game_sens =val 
        self .tracker .windmouse_in_game_sens =val 
        self ._log_config (f"WindMouse in-game sens set to {val }")
    def _on_windmouse_fov_changed (self ,val ):
        """Handle WindMouse FOV change"""
        config .windmouse_fov =val 
        self .tracker .windmouse_fov =val 
        self ._log_config (f"WindMouse FOV set to {val }")
    def _on_windmouse_gravity_changed (self ,val ):
        """Handle WindMouse Gravity change"""
        config .windmouse_gravity =val 
        self .tracker .windmouse_gravity =val 
        self ._log_config (f"WindMouse Gravity set to {val }")
    def _on_windmouse_wind_changed (self ,val ):
        """Handle WindMouse Wind change"""
        config .windmouse_wind =val 
        self .tracker .windmouse_wind =val 
        self ._log_config (f"WindMouse Wind set to {val }")
    def _on_windmouse_max_step_changed (self ,val ):
        """Handle WindMouse Max Step change"""
        config .windmouse_max_step =val 
        self .tracker .windmouse_max_step =val 
        self ._log_config (f"WindMouse Max Step set to {val }")
    def _on_windmouse_friction_changed (self ,val ):
        """Handle WindMouse Friction change"""
        config .windmouse_friction =val 
        self .tracker .windmouse_friction =val 
        self ._log_config (f"WindMouse Friction set to {val }")
    def _on_windmouse_reaction_time_changed (self ,val ):
        """Handle WindMouse Reaction Time change"""
        config .windmouse_reaction_time =val 
        self .tracker .windmouse_reaction_time =val 
        self ._log_config (f"WindMouse Reaction Time set to {val }")
    def _update_connection_ui (self ):
        """Update UI based on selected connection type"""
        if self .connection_type =="NDI":
            self .ndi_frame .pack (pady =5 ,fill ="x",padx =10 )
            self .udp_frame .pack_forget ()
        else :
            self .ndi_frame .pack_forget ()
            self .udp_frame .pack (pady =5 ,fill ="x",padx =10 )
    def _refresh_udp_sources (self ):
        """Refresh UDP connection parameters"""
        try :
            self .udp_ip =self .udp_ip_entry .get ().strip ()
            self .udp_port =int (self .udp_port_entry .get ().strip ())
            if not self .udp_ip or self .udp_port <=0 or self .udp_port >65535 :
                self .status_label .configure (text ="Invalid IP or Port",text_color ="red")
                return 
            self .status_label .configure (text ="UDP parameters updated",text_color ="green")
            logger .info (f"UDP parameters updated: {self .udp_ip }:{self .udp_port }")
        except ValueError :
            self .status_label .configure (text ="Invalid port number",text_color ="red")
        except Exception as e :
            self .status_label .configure (text =f"Error: {e }",text_color ="red")
            logger .error (f"Error refreshing UDP sources: {e }")
    def _connect_to_udp (self ):
        """Connect to UDP stream"""
        try :
            self ._refresh_udp_sources ()
            if self .connected :
                self ._disconnect_all ()
            self .udp_receiver =self .udp_manager .create_receiver (
            self .udp_ip ,
            self .udp_port ,
            self .udp_target_fps 
            )
            self .udp_receiver .set_frame_callback (self ._process_udp_frame )
            success =self .udp_receiver .connect ()
            if success :
                self .connected =True 
                self .status_label .configure (text =f"Connected to UDP {self .udp_ip }:{self .udp_port }",text_color ="green")
                logger .info (f"Connected to UDP stream: {self .udp_ip }:{self .udp_port }")
            else :
                self .status_label .configure (text ="Failed to connect to UDP",text_color ="red")
        except Exception as e :
            self .status_label .configure (text =f"UDP connection error: {e }",text_color ="red")
            logger .error (f"UDP connection error: {e }")
    def _disconnect_all (self ):
        """Disconnect from all sources"""
        try :
            if hasattr (self ,'receiver')and self .receiver :
                self .receiver .set_source (None )
            if self .udp_receiver :
                self .udp_receiver .disconnect ()
                self .udp_receiver =None 
            self .connected =False 
            self .status_label .configure (text ="Disconnected",text_color ="red")
        except Exception as e :
            logger .error (f"Error during disconnect: {e }")
    def _process_udp_frame (self ,frame ):
        """Process UDP frame for detection (similar to NDI processing)"""
        try :
            rgb_img =cv2 .cvtColor (frame ,cv2 .COLOR_BGR2RGB )
            bgr_img =frame .copy ()
            detection_results ,mask =perform_detection (self .tracker .model ,bgr_img )
            cv2 .imshow ("MASK",mask )
            cv2 .waitKey (1 )
            targets =[]
            if detection_results :
                for det in detection_results :
                    try :
                        x ,y ,w ,h =det ['bbox']
                        conf =det .get ('confidence',1.0 )
                        x1 ,y1 =int (x ),int (y )
                        x2 ,y2 =int (x +w ),int (y +h )
                        y1 *=1.03 
                        self .tracker ._draw_body (bgr_img ,x1 ,y1 ,x2 ,y2 ,conf )
                        head_positions =self .tracker ._estimate_head_positions (x1 ,y1 ,x2 ,y2 ,bgr_img )
                        for head_cx ,head_cy ,bbox in head_positions :
                            self .tracker ._draw_head_bbox (bgr_img ,head_cx ,head_cy )
                            d =math .hypot (head_cx -frame .shape [1 ]/2.0 ,head_cy -frame .shape [0 ]/2.0 )
                            targets .append ((head_cx ,head_cy ,d ))
                    except Exception as e :
                        logger .error (f"Error in UDP frame processing: {e }")
            self .tracker .targets =targets 
            try :
                class MockFrame :
                    def __init__ (self ,width ,height ):
                        self .xres =width 
                        self .yres =height 
                mock_frame =MockFrame (frame .shape [1 ],frame .shape [0 ])
                self .tracker ._draw_fovs (bgr_img ,mock_frame )
            except Exception as e :
                logger .error (f"Error drawing FOVs on UDP frame: {e }")
            try :
                cv2 .imshow ("Detection",bgr_img )
                cv2 .waitKey (1 )
            except Exception as e :
                logger .error (f"Error showing detection window: {e }")
            try :
                self .tracker ._aim_and_move (targets ,mock_frame ,bgr_img )
            except Exception as e :
                logger .error (f"Error in aim and move: {e }")
        except Exception as e :
            logger .error (f"Error processing UDP frame: {e }")
    def _update_performance_stats (self ):
        """Update performance monitoring display"""
        try :
            if self .connection_type =="UDP"and self .udp_receiver :
                stats =self .udp_receiver .get_performance_stats ()
                self .fps_label .configure (text =f"FPS: {stats ['current_fps']:.1f}")
                self .processing_fps_label .configure (text =f"Processing FPS: {stats ['processing_fps']:.1f}")
                self .delay_label .configure (text =f"Delay: {stats ['receive_delay_ms']:.1f}ms")
            else :
                self .fps_label .configure (text ="FPS: N/A")
                self .processing_fps_label .configure (text ="Processing FPS: N/A")
                self .delay_label .configure (text ="Delay: N/A")
        except Exception as e :
            logger .error (f"Error updating performance stats: {e }")
    def _process_source_updates (self ):
        while not self .source_queue .empty ():
            names =self .source_queue .get ()
            self ._apply_sources_to_ui (names )
        self .after (100 ,self ._process_source_updates )
    def _refresh_sources (self ):
        try :
            names =self .finder .get_source_names ()or []
        except Exception :
            names =[]
        if names :
            self .ndi_sources =names 
            self .source_option .configure (values =names )
            self .source_option .set (names [0 ])
            self .selected_source =names [0 ]
            self .status_label .configure (text ="Sources refreshed",text_color ="green")
        else :
            self .source_option .configure (values =["(no sources)"])
            self .source_option .set ("(no sources)")
            self .selected_source =None 
            self .status_label .configure (text ="No sources found",text_color ="orange")
    def _connect_to_selected (self ):
        if not self .ndi_sources :
            self .status_label .configure (text ="No NDI sources available",text_color ="orange")
            return 
        if self .selected_source is None :
            self .selected_source =self .ndi_sources [0 ]
            self .source_option .set (self .selected_source )
        try :
            if self .connected :
                self ._disconnect_all ()
            with self .finder .notify :
                src =self .finder .get_source (self .selected_source )
                self .receiver .set_source (src )
                self .connected =True 
                self .status_label .configure (text =f"Connected to {self .selected_source }",text_color ="green")
        except Exception as e :
            self .status_label .configure (text =f"Failed to connect: {e }",text_color ="red")
    def _update_connection_status_loop (self ):
        try :
            if self .connection_type =="NDI":
                is_conn =self .receiver .is_connected ()
                self .connected =is_conn 
                if is_conn :
                    self .status_label .configure (text =f"Connected to {self .selected_source }",text_color ="green")
                else :
                    self .status_label .configure (text ="Disconnected",text_color =self ._pulse_next_color ())
            elif self .connection_type =="UDP":
                if self .udp_receiver :
                    is_conn =self .udp_receiver .is_connected and self .udp_receiver .is_receiving 
                    self .connected =is_conn 
                    if is_conn :
                        self .status_label .configure (text =f"Connected to UDP {self .udp_ip }:{self .udp_port }",text_color ="green")
                    else :
                        self .status_label .configure (text ="UDP Disconnected",text_color =self ._pulse_next_color ())
                else :
                    self .connected =False 
                    self .status_label .configure (text ="UDP Not Connected",text_color =self ._pulse_next_color ())
            self ._update_performance_stats ()
        except Exception as e :
            logger .error (f"Error in connection status loop: {e }")
        self .after (500 ,self ._update_connection_status_loop )

    def _pulse_next_color (self ):
        try :
            if not hasattr (self ,"_pulse_phase"):
                self ._pulse_phase =0.0 
            self ._pulse_phase +=0.2 
            if self ._pulse_phase >2 *math .pi :
                self ._pulse_phase =0.0 
            t =(math .sin (self ._pulse_phase )+1.0 )/2.0 
            def _hex_to_rgb (h ):
                h =h .lstrip ('#')
                return tuple (int (h [i :i +2 ],16 )for i in (0 ,2 ,4 ))
            def _rgb_to_hex (rgb ):
                return '#%02x%02x%02x'%rgb 
            c1 =_hex_to_rgb ("#ff3b30")
            c2 =_hex_to_rgb ("#ff8b80")
            r =int (c1 [0 ]*(1 -t )+c2 [0 ]*t )
            g =int (c1 [1 ]*(1 -t )+c2 [1 ]*t )
            b =int (c1 [2 ]*(1 -t )+c2 [2 ]*t )
            return _rgb_to_hex ((r ,g ,b ))
        except Exception :
            return "red"
    def _on_finder_change (self ):
        try :
            names =self .finder .get_source_names ()or []
        except Exception :
            names =[]
        self .source_queue .put (names )
    def _apply_sources_to_ui (self ,names ):
        self .ndi_sources =names 
        if names :
            self .source_option .configure (values =names )
            self .source_option .set (names [0 ])
            self .selected_source =names [0 ]
        else :
            self .source_option .configure (values =["(no sources)"])
            self .source_option .set ("(no sources)")
            self .selected_source =None 
    def _on_close (self ):
        try :
            self .tracker .stop ()
        except Exception :
            pass 
        try :
            if self .finder :
                self .finder .close ()
        except Exception :
            pass 
        self .destroy ()
        try :
            cv2 .destroyAllWindows ()
        except Exception :
            pass 
if __name__ =="__main__":
    ctk .set_appearance_mode ("Dark")
    try :
        ctk .set_default_color_theme ("themes/ggp_pro.json")
    except Exception :
        pass 
    app =ViewerApp ()
    app .protocol ("WM_DELETE_WINDOW",app ._on_close )
    app .mainloop ()
