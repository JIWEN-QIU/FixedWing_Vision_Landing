import importlib.util, re, sys, unittest
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location("guardmod", "test/phase3_ground_alignment_protocol_test.py")
m = importlib.util.module_from_spec(spec)
sys.modules["guardmod"] = m
spec.loader.exec_module(m)

def run(label):
    suite = unittest.TestLoader().loadTestsFromName(
        "test_no_raw_visual_angles_cross_the_px4_boundary",
        unittest.TestLoader().__class__ and m.GroundAlignmentProtocolTest)
    res = unittest.TextTestRunner(verbosity=0, stream=open("/dev/null","w")).run(suite)
    bad = len(res.failures) + len(res.errors)
    print(f"  {label:34} ran={res.testsRun} failures+errors={bad}")
    return bad

print("=== guard test with the SHIPPED anchoring (\\Z) ===")
a = run("shipped \\Z")

print("=== same test with anchoring reverted to $ in memory ===")
m._IDENTIFIER = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
m._CONSTANT_VALUE = re.compile(r"^(?:[A-Za-z_][A-Za-z0-9_]*|[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?|0[xX][0-9A-Fa-f]+)$")
m._MSG_DECLARATION = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*\s*(?:\[[0-9]*\])?)\s+([A-Za-z_][A-Za-z0-9_]*)$")
b = run("reverted $")

print()
print("  shipped passes      :", a==0)
print("  revert is DETECTED  :", b>0)
