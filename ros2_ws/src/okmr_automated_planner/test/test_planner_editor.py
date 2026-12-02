from pathlib import Path
import tempfile,unittest,yaml
from unittest.mock import Mock,patch
from okmr_automated_planner.planner_editor import PlannerEditor
from okmr_automated_planner.machine_config_file_parser import MachineConfigFileParser
from tkinter import Tcl,StringVar

EDITOR='okmr_automated_planner.planner_editor'
class TestEditor(unittest.TestCase):
    def setUp(self):
        self.ed=PlannerEditor.__new__(PlannerEditor)
        self.ed.name=StringVar(master=Tcl(),value='root')
        self.ed.body={'states':[],'transitions':[]}
        self.ed.tables={};self.ed.dirty=False;self.ed.window=Mock()
    def test_load_edit_export(self):
        root = Path(__file__).resolve().parents[1] / 'state_machine_configs/competition/root.yaml'
        with patch(EDITOR+'.filedialog.askopenfilename',return_value=root):
            self.ed.load()
        self.ed.apply_row('states',4,{'name':'review_gate','timeout':3,'config_path':'tasks/gate.yaml'})
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'edited.yaml'
            with patch(EDITOR+'.filedialog.asksaveasfilename',return_value=path):
                self.ed.save()
            parsed=MachineConfigFileParser(path)
            self.assertEqual(parsed.get_states()[4],self.ed.body['states'][4])
            self.assertTrue(any(e['source']=='review_gate' for e in parsed.get_transitions()))
            self.assertTrue(any(e['dest']=='review_gate' for e in parsed.get_transitions()))
    def test_invalid_destination_and_referenced_deletion(self):
        self.ed.apply_row('states',None,{'name':'gate'})
        edge={'source':'initializing','trigger':'initialized','dest':'gate'}
        self.ed.apply_row('transitions',None,edge)
        with self.assertRaises(ValueError): self.ed.apply_row('transitions',0,dict(edge,dest='*'))
        with self.assertRaises(ValueError): self.ed.apply_row('states',0,None)
        self.ed.apply_row('transitions',0,None)
        self.ed.apply_row('states',0,None)
        self.assertEqual(self.ed.body,{'states':[],'transitions':[]})
if __name__=='__main__':unittest.main()
