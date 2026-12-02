"""No hardware/systemd actions: stop must never read an unrelated historical bag."""
import contextlib,io,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import control
class StopReporting(unittest.TestCase):
    def invoke(self,action,sensors=False,recorder=False):
        with tempfile.TemporaryDirectory() as d:
            runtime=Path(d);(runtime/'latest_session.txt').write_text('/must/not/read/historical/bag\n')
            calls=[];output=io.StringIO()
            with patch.object(control,'RUNTIME',runtime),patch.object(control,'active',side_effect=lambda u:recorder if u==control.RECORDER else sensors),patch.object(control,'run',side_effect=lambda a:calls.append(a)),patch.object(sys,'argv',['control.py',action]),contextlib.redirect_stdout(output):control.main()
            return calls,output.getvalue()
    def test_idle_stop_no_historical_json(self):
        calls,out=self.invoke('stop');self.assertEqual(calls,[]);self.assertIn('当前没有运行中的录包',out);self.assertNotIn('session',out)
    def test_sensor_only_stop(self):
        calls,out=self.invoke('stop',sensors=True);self.assertEqual(calls,[['systemctl','stop',control.SENSORS]]);self.assertIn('已停止传感器',out)
    def test_stop_both_in_order(self):
        calls,out=self.invoke('stop',True,True);self.assertEqual(calls,[['systemctl','stop',control.RECORDER],['systemctl','stop',control.SENSORS]]);self.assertIn('已停止本次录包',out)
    def test_record_stop_leaves_sensors(self):
        calls,out=self.invoke('record-stop',True,True);self.assertEqual(calls,[['systemctl','stop',control.RECORDER]])
if __name__=='__main__':unittest.main()
