"""Camera-free rendering is explicit; retained sensors are byte-for-byte equal."""
import sys, unittest, copy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from carla_runtime_profile import sensor_mapping
class RenderProfileTests(unittest.TestCase):
    def test_only_camera_removed(self):
        source={'enabled_sensors':['lidar','cam','imu','gnss'],'sensor_mappings':{k:{'carla_type':v,'parameters':{'frequency':20,'noise':0}} for k,v in [('lidar','sensor.lidar.ray_cast'),('cam','sensor.camera.rgb'),('imu','sensor.other.imu'),('gnss','sensor.other.gnss')]}}
        before=copy.deepcopy(source);result=sensor_mapping(source,'no-rendering')
        self.assertEqual(source,before)
        self.assertEqual(result['enabled_sensors'],['lidar','imu','gnss'])
        for name in result['enabled_sensors']:self.assertEqual(result['sensor_mappings'][name],source['sensor_mappings'][name])
        self.assertEqual(sensor_mapping(source,'gui'),source)
        self.assertEqual(sensor_mapping(source,'offscreen'),source)
    def test_unknown_sensor_set_fails(self):
        with self.assertRaises(ValueError):sensor_mapping({'enabled_sensors':[],'sensor_mappings':{}},'no-rendering')
