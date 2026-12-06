import importlib.util, sys
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location("g", "test/phase3_ground_alignment_protocol_test.py")
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)

print("=== anchoring now in force ===")
for label,rx in (("_IDENTIFIER",m._IDENTIFIER),("_CONSTANT_VALUE",m._CONSTANT_VALUE),("_MSG_DECLARATION",m._MSG_DECLARATION)):
    print(f"  {label:17} ...{rx.pattern[-6:]!r}")
print()
print("=== prefix-match regression closed ===")
for probe in ("abc\n","abc","abc\n\n","abc\r"):
    print(f"  _IDENTIFIER.match({probe!r}) -> {bool(m._IDENTIFIER.match(probe))}")
print("  _CONSTANT_VALUE.match('1\\n') ->", bool(m._CONSTANT_VALUE.match("1\n")))
print()
print("=== R1 exploit now closed ===")
holes=0
for forbidden in m.FORBIDDEN_BOUNDARY_NAMES:
    for ref,label in (("&#10;","LF"),("&#13;","CR"),("&#9;","TAB"),("","none")):
        xml=f'<messages><message name="X"><field type="float" name="{forbidden}{ref}"/></message></messages>'
        try:
            n=m._declared_dialect_names(xml)
            t=m.boundary_tripwire(n)
            if ref=="" and not t: holes+=1; print(f"  {forbidden} {label}: LEAK (plain name should trip)")
            print(f"  {forbidden:22} {label:4} RAISED-no  tripwire={t}  {'<-- HOLE' if t and ref else 'caught'}")
        except ValueError as e:
            print(f"  {forbidden:22} {label:4} RAISED ValueError: caught")
print(f"  holes remaining: {holes}")
print()
print("=== no regression: production + legitimate forms ===")
import pathlib
ROOT=pathlib.Path(".").resolve()
bn=set()
for f in ("GroundAlignmentRequest.msg","GroundAlignmentStatus.msg"):
    bn |= m._declared_msg_field_names((ROOT/"msg"/f).read_text())
bn |= m._declared_dialect_names((ROOT/"src/modules/mavlink/mavlink/message_definitions/v1.0/development.xml").read_text())
print("  production tripwire (must be True):", m.boundary_tripwire(bn))
print("  runway_heading_error_deg allowed  :", "runway_heading_error_deg" in bn)
print("  forbidden present in production   :", sorted(bn & set(m.FORBIDDEN_BOUNDARY_NAMES)) or "none")
consts=m._declared_msg_field_names("uint64 timestamp\nuint8 PROTOCOL_VERSION = 1\nuint8 MASK = 0x1\nbool FLAG_ENABLED = true\nuint8[4] COUNTS = 1\nfloat32 target_ground_heading_rad_ned\n")
print("  well-formed constants still parse :", consts=={"timestamp","target_ground_heading_rad_ned"})
pad=m._declared_msg_field_names("uint64 timestamp\nfloat32 heading_error_deg \n")
print("  .msg padded name still caught     :", "heading_error_deg" in pad and not m.boundary_tripwire(pad))
