import copy
import unittest
from fractions import Fraction
from convert_mfinstseg import convert
from evaluate_features import evaluate


class MFInstSegTests(unittest.TestCase):
    def fixture(self):
        return [["part", dict(seg={"0":12,"1":12,"2":24,"3":1},
            inst=[[1,1,0,0],[1,1,0,0],[0,0,0,0],[0,0,0,1]],
            bottom={"0":0,"1":1,"2":0,"3":0})]]

    def test_conversion_and_metrics(self):
        truth = convert(self.fixture(), "part")
        self.assertEqual(truth["stock_faces"], [2])
        self.assertEqual(truth["instances"][0]["family"], "mfinstseg:12")
        self.assertEqual(truth["instances"][0]["bottom"], [1])
        self.assertEqual(truth["instances"][1]["faces"], [3])
        inv = dict(schema="drafton.feature-inventory.v1", geometry_id=7, complete=True,
            faces=[dict(id=x) for x in [10,20,30,40]], instances=[
                dict(id=0,family="blind",faces=[10,20],bottom=[20],grade="candidate",disposition="primary"),
                dict(id=1,family="through",faces=[40],bottom=[],grade="candidate",disposition="primary")])
        align = dict(schema="drafton.face-alignment.v1",geometry_id=7,case_id="part",
            pairs=[[10,0],[20,1],[30,2],[40,3]])
        classes = {"blind":"mfinstseg:12","through":"mfinstseg:01"}
        r = evaluate(inv,truth,align,classes,"raw",Fraction(1,2))
        self.assertEqual(r["overall"]["f1"],1)
        self.assertEqual(r["bottom"]["iou"],1)
        self.assertEqual(r["semantic"]["accuracy"],1)
        inv["instances"].append(dict(id=2,family="through",faces=[20,30],bottom=[30],
            grade="candidate",disposition="primary"))
        r = evaluate(inv,truth,align,classes,"raw",Fraction(1,2))
        self.assertEqual(r["semantic"]["ambiguous"],1)
        self.assertEqual(r["semantic"]["accuracy"],0.5)
        self.assertEqual(r["bottom"]["iou"],0.5)
        self.assertEqual(r["overall"]["fp"],1)

    def test_malformed(self):
        for kind in ("asymmetry","nontransitive","stock","class","missing","bottom","diagonal"):
            data = copy.deepcopy(self.fixture())
            v = data[0][1]
            if kind == "asymmetry": v["inst"][1][0]=0
            elif kind == "nontransitive": v["inst"][1][3]=v["inst"][3][1]=1
            elif kind == "stock": v["inst"][2][2]=1
            elif kind == "class": v["seg"]["1"]=1
            elif kind == "missing": del v["seg"]["1"]
            elif kind == "bottom": v["bottom"]["2"]=1
            else: v["inst"][3][3]=0
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                convert(data)
        with self.assertRaises(ValueError):
            convert(self.fixture(),"wrong")


if __name__ == "__main__":
    unittest.main()
