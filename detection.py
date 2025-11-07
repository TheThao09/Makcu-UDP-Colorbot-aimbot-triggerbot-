import cv2 
import numpy as np 
from config import config 
_model =None 
_class_names ={}
HSV_MIN =None 
HSV_MAX =None 
def test ():
    print ("HSV Detection test initialized")
    dummy_img =np .zeros ((100 ,100 ,3 ),dtype =np .uint8 )
    hsv_img =cv2 .cvtColor (dummy_img ,cv2 .COLOR_BGR2HSV )
    print ("HSV conversion done")
def _hsv_bounds_from_degrees (hmin_deg ,smin ,vmin ,hmax_deg ,smax ,vmax ):
    """
    Accept HSV where Hue is 0-360 degrees and S/V are 0-255,
    then convert to OpenCV HSV where Hue is 0-179 and S/V are 0-255.
    """
    hmin_cv =int (max (0 ,min (179 ,round (hmin_deg /2 ))))
    hmax_cv =int (max (0 ,min (179 ,round (hmax_deg /2 ))))
    smin_cv =int (max (0 ,min (255 ,smin )))
    vmin_cv =int (max (0 ,min (255 ,vmin )))
    smax_cv =int (max (0 ,min (255 ,smax )))
    vmax_cv =int (max (0 ,min (255 ,vmax )))
    return (
    np .array ([hmin_cv ,smin_cv ,vmin_cv ],dtype =np .uint8 ),
    np .array ([hmax_cv ,smax_cv ,vmax_cv ],dtype =np .uint8 ),
    )
def load_model (model_path =None ):
    global _model ,_class_names ,HSV_MIN ,HSV_MAX 
    config .model_load_error =""
    try :
        print ("Loading HSV parameters (Hue 0-360 degrees)...")
        def p2v (p ):
            return int (max (0 ,min (255 ,round ((p /100.0 )*255 ))))
        yellow_deg =[60 ,125 ,150 ,60 ,255 ,255 ]
        purple_deg =[286 ,p2v (50 ),p2v (81 ),314 ,p2v (100 ),p2v (101 )]
        if config .color =="yellow":
            HSV_MIN ,HSV_MAX =_hsv_bounds_from_degrees (
            yellow_deg [0 ],yellow_deg [1 ],yellow_deg [2 ],
            yellow_deg [3 ],yellow_deg [4 ],yellow_deg [5 ]
            )
            print ("Loaded HSV (deg) for yellow")
        elif config .color =="purple":
            HSV_MIN ,HSV_MAX =_hsv_bounds_from_degrees (
            purple_deg [0 ],purple_deg [1 ],purple_deg [2 ],
            purple_deg [3 ],purple_deg [4 ],purple_deg [5 ]
            )
            print ("Loaded HSV (deg) for purple: H[288,310], S[20%,100%], V[95%,100%]")
        else :
            raise ValueError (f"Unknown color {config .color }")
        _model =(HSV_MIN ,HSV_MAX )
        _class_names ={"color":"Target Color"}
        config .model_classes =list (_class_names .values ())
        config .model_file_size =0 
        return _model ,_class_names 
    except Exception as e :
        config .model_load_error =f"Failed to load HSV params: {e }"
        _model ,_class_names =None ,{}
        return None ,{}
def reload_model (model_path =None ):
    return load_model (model_path )
def has_color_vertical_line (mask ,x ,y1 ,y2 ):
    """
    Vérifie si une colonne verticale à la position x contient des pixels non nuls.
    """
    line =mask [y1 :y2 ,x ]
    return np .any (line >0 )
def merge_close_rects (rects ,centers ,dist_threshold =250 ):
    merged ,merged_centers =[],[]
    used =[False ]*len (rects )
    for i ,(r1 ,c1 )in enumerate (zip (rects ,centers )):
        if used [i ]:
            continue 
        x1 ,y1 ,w1 ,h1 =r1 
        cx1 ,cy1 =c1 
        nx ,ny ,nw ,nh =x1 ,y1 ,w1 ,h1 
        cxs ,cys =[cx1 ],[cy1 ]
        for j ,(r2 ,c2 )in enumerate (zip (rects ,centers )):
            if i ==j or used [j ]:
                continue 
            x2 ,y2 ,w2 ,h2 =r2 
            cx2 ,cy2 =c2 
            if (x1 <x2 +w2 and x1 +w1 >x2 )and (y1 <y2 +h2 and y1 +h1 >y2 ):
                nx ,ny =min (nx ,x2 ),min (ny ,y2 )
                nw =max (nx +nw ,x2 +w2 )-nx 
                nh =max (ny +nh ,y2 +h2 )-ny 
                cxs .append (cx2 )
                cys .append (cy2 )
                used [j ]=True 
        used [i ]=True 
        merged .append ((nx ,ny ,nw ,nh ))
        merged_centers .append ((int (np .mean (cxs )),int (np .mean (cys ))))
    return merged ,merged_centers 
def triggerbot_detect (model ,roi ):
    """
    Détecte si la couleur est présente dans le ROI.
    Renvoie True si au moins un pixel détecté, False sinon.

    Params:
        model : tuple (HSV_MIN, HSV_MAX)
        roi : image BGR de la zone à analyser
    """
    if model is None or roi is None :
        return False 
    hsv_roi =cv2 .cvtColor (roi ,cv2 .COLOR_BGR2HSV )
    mask =cv2 .inRange (hsv_roi ,model [0 ],model [1 ])
    kernel =np .ones ((3 ,3 ),np .uint8 )
    mask =cv2 .morphologyEx (mask ,cv2 .MORPH_CLOSE ,kernel )
    return np .any (mask >0 )
def perform_detection (model ,image ):
    """
    Détecte les zones colorées dans l'image et fusionne les rectangles proches.
    """
    if model is None :
        return None 
    hsv_img =cv2 .cvtColor (image ,cv2 .COLOR_BGR2HSV )
    mask =cv2 .inRange (hsv_img ,model [0 ],model [1 ])
    kernel =np .ones ((30 ,15 ),np .uint8 )
    mask =cv2 .morphologyEx (mask ,cv2 .MORPH_CLOSE ,kernel )
    mask =cv2 .dilate (mask ,kernel ,iterations =1 )
    contours ,_ =cv2 .findContours (mask ,cv2 .RETR_EXTERNAL ,cv2 .CHAIN_APPROX_SIMPLE )
    rects ,centers =[],[]
    for c in contours :
        x ,y ,w ,h =cv2 .boundingRect (c )
        cx ,cy =x +w //2 ,y +h //2 
        if not has_color_vertical_line (mask ,cx ,y ,y +h ):
            continue 
        rects .append ((x ,y ,w ,h ))
        centers .append ((cx ,cy ))
    merged_rects ,merged_centers =merge_close_rects (rects ,centers )
    return [{"class":"player","bbox":r ,"confidence":1.0 }for r in merged_rects ],mask 
def get_class_names ():
    return _class_names 
def get_model_size (model_path =None ):
    return 0 
