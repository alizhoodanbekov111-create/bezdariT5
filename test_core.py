import sys, unittest, subprocess, json, ast
from pathlib import Path
import numpy as np
import cv2
import yaml
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'app'))
from algorithms import map_options
from aruco_core import Detector

class TestCore(unittest.TestCase):
    def test_known_goal(self):
        g=np.full((50,80),-1); g[10:40,10:65]=0
        self.assertTrue(map_options(g,.05,(25,20),(25,50))[0])
    def test_unknown_goal(self):
        g=np.full((50,80),-1); g[10:40,10:55]=0
        direct,opts=map_options(g,.05,(25,20),(25,75))
        self.assertFalse(direct); self.assertTrue(opts)
        self.assertTrue(all(g[p]==0 for p in opts))
    def test_disconnected_goal(self):
        g=np.zeros((70,90),int); g[:,40:45]=100
        self.assertFalse(map_options(g,.05,(30,20),(30,70))[0])
    def test_aruco_real_ids(self):
        d=Detector(); dictionary=d.dictionary
        for i in [0,7,23,49]:
            marker=(cv2.aruco.generateImageMarker(dictionary,i,120) if hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.drawMarker(dictionary,i,120))
            image=np.full((240,240),255,np.uint8); image[60:180,60:180]=marker
            self.assertEqual(d.detect(image),[i])
        self.assertEqual(d.detect(np.full((240,240),255,np.uint8)),[])
    def test_protocol(self):
        result=subprocess.check_output([sys.executable,str(ROOT/'app/ping.py')],text=True)
        self.assertEqual(json.loads(result)['supported_tasks'],['T5']); self.assertEqual(len(result.splitlines()),1)
    def test_configs(self):
        for p in (ROOT/'config').glob('*.yaml'): self.assertIsInstance(yaml.safe_load(p.read_text()),dict)
        for p in (ROOT/'config').glob('*.xml'): self.assertEqual(ET.parse(p).getroot().tag,'root')
        for p in (ROOT/'app').glob('*.py'): ast.parse(p.read_text())

if __name__=='__main__': unittest.main()
