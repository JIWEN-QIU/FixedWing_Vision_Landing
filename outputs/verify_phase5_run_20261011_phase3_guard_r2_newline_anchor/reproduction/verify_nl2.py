import importlib.util, re, sys  # NOTE: module was loaded as `m` above; it is intentionally NOT registered in sys.modules
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location("g", "test/phase3_ground_alignment_protocol_test.py")
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)

print("=== R1 exploit, stated correctly ===")
for forbidden in m.FORBIDDEN_BOUNDARY_NAMES:
    for ref,label in (("&#10;","LF"),("&#13;","CR"),("&#9;","TAB")):
        xml=f'<messages><message name="X"><field type="float" name="{forbidden}{ref}"/></message></messages>'
        try:
            m._declared_dialect_names(xml); print(f"  {forbidden:22} {label}: ACCEPTED  <-- HOLE")
        except ValueError:
            print(f"  {forbidden:22} {label}: raised ValueError (caught)  <-- FIXED")
    # the plain name must still be seen and must trip -- this is the guard working
    n=m._declared_dialect_names(f'<messages><message name="X"><field type="float" name="{forbidden}"/></message></messages>')
    print(f"  {forbidden:22} plain: seen={forbidden in n} tripwire={m.boundary_tripwire(n)} (False = guard fires, correct)")

print()
print("=== FALSIFIABILITY: revert anchoring to $ in-memory; the new counterexample must then fail ===")
m._IDENTIFIER = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
m._CONSTANT_VALUE = re.compile(r"^(?:[A-Za-z_][A-Za-z0-9_]*|[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?|0[xX][0-9A-Fa-f]+)$")
m._MSG_DECLARATION = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*\s*(?:\[[0-9]*\])?)\s+([A-Za-z_][A-Za-z0-9_]*)$")
survived=0
for forbidden in m.FORBIDDEN_BOUNDARY_NAMES:
    xml=f'<messages><message name="X"><field type="float" name="{forbidden}&#10;"/></message></messages>'
    try:
        n=m._declared_dialect_names(xml)
        print(f"  with '$': {forbidden:22} ACCEPTED tripwire={m.boundary_tripwire(n)}  <-- counterexample WOULD detect this")
    except ValueError:
        survived+=1; print(f"  with '$': {forbidden:22} still raised (counterexample blind)")
print("  counterexamples that would be blind to the revert:", survived, "(0 expected)")

print()
print("=== run the actual test suite against the reverted regexes (proves the in-test counterexample fires) ===")
import unittest
suite=unittest.TestLoader().loadTestsFromName("test_no_raw_visual_angles_cross_the_px4_boundary",
                                              m.GroundAlignmentProtocolTest)
res=unittest.TextTestRunner(verbosity=0).run(suite)
print("  with '$' anchoring reverted: failures/errors =", len(res.failures)+len(res.errors), "(nonzero expected)")
