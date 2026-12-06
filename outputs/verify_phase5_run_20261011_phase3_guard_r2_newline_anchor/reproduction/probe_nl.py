import importlib.util, sys
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location("g", "test/phase3_ground_alignment_protocol_test.py")
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)

print("regex source _IDENTIFIER     :", m._IDENTIFIER.pattern)
print("regex source _CONSTANT_VALUE :", m._CONSTANT_VALUE.pattern)
print("regex source _MSG_DECLARATION:", m._MSG_DECLARATION.pattern)
print()
print("=== prefix-match evidence (re.match, $-anchor) ===")
for probe in ("abc\n", "abc\r", "abc\n\n", "abc "):
    print(f"  _IDENTIFIER.match({probe!r}) -> {bool(m._IDENTIFIER.match(probe))}")
print()
print("=== the R1 exploit: XML character reference newline ===")
for forbidden in m.FORBIDDEN_BOUNDARY_NAMES:
    xml = f'<messages><message name="X"><field type="float" name="{forbidden}&#10;"/></message></messages>'
    try:
        names = m._declared_dialect_names(xml)
        trip = m.boundary_tripwire(names)
        print(f"  {forbidden!r:26} ACCEPTED names={sorted(repr(n) for n in names)}")
        print(f"      boundary_tripwire -> {trip}   {'*** HOLE: guard did NOT fail ***' if trip else '(caught)'}")
    except Exception as e:
        print(f"  {forbidden!r:26} RAISED {type(e).__name__}: {e}")

print()
print("=== every character-reference whitespace variant (LF / CR / TAB) ===")
for ref,label in (("&#10;","LF"),("&#13;","CR"),("&#9;","TAB")):
    xml = f'<messages><message name="X"><field type="float" name="heading_error_deg{ref}"/></message></messages>'
    try:
        n = m._declared_dialect_names(xml); print(f"  {label:4} ACCEPTED tripwire={m.boundary_tripwire(n)}")
    except Exception as e:
        print(f"  {label:4} RAISED {e}")
