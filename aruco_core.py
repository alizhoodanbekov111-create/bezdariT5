import cv2
import numpy as np

class Detector:
    def __init__(self):
        a=cv2.aruco
        self.dictionary=a.getPredefinedDictionary(a.DICT_4X4_50)
        self.params=a.DetectorParameters() if hasattr(a,'DetectorParameters') else a.DetectorParameters_create()
        self.params.cornerRefinementMethod=a.CORNER_REFINE_SUBPIX
        self.params.adaptiveThreshWinSizeMin=3
        self.params.adaptiveThreshWinSizeMax=33
        self.params.adaptiveThreshWinSizeStep=6
        self.params.errorCorrectionRate=.5
        self.detector=a.ArucoDetector(self.dictionary,self.params) if hasattr(a,'ArucoDetector') else None

    def detect(self,gray):
        if self.detector is not None:
            corners,ids,_=self.detector.detectMarkers(gray)
        else:
            corners,ids,_=cv2.aruco.detectMarkers(gray,self.dictionary,parameters=self.params)
        if ids is None: return []
        result=set()
        for c,i in zip(corners,ids.flatten()):
            c=c.reshape(4,2)
            if cv2.contourArea(c.astype(np.float32))>=64 and 0<=int(i)<50:
                result.add(int(i))
        return sorted(result)

