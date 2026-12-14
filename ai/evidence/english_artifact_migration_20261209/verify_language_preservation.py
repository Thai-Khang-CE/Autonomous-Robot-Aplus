from pathlib import Path
import re,json,hashlib,collections,time
root=Path.cwd();folder=root/"ai/evidence/english_artifact_migration_20261209"
backup=Path("/home/nvviet05/robot_aplus_ws/verification_artifacts/english_artifact_migration_20261209/originals")
inventory=json.loads((folder/"inventory.json").read_text())
vietnamese=re.compile("[\u0102\u0103\u0110\u0111\u01A0\u01A1\u01AF\u01B0\u1EA0-\u1EF9]")
proper_names=["Nguyễn Văn Viết","Võ Tuấn Bình"]
number=re.compile(r"[+-]?(?:[0-9]+(?:[.,][0-9]+)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?")
def clean(text):
    return re.sub(r"<!--[\s\S]*?-->","",text)
def nums(text):
    return collections.Counter(x.replace(",",".") for x in number.findall(clean(text)))
def links(text):
    return collections.Counter(re.findall(r"\]\(([^)]+)\)",text))
def inline(text):
    return collections.Counter(re.findall(r"(?<!`)`([^`\n]+)`(?!`)",text))
reports=[];immutable_changed=[]
for item in inventory:
    path=root/item["path"];data=path.read_bytes()
    if item["kind"]=="immutable_evidence_or_archived_source":
        if hashlib.sha256(data).hexdigest()!=item["original_sha256"]:immutable_changed.append(item["path"])
        continue
    if item["kind"]!="current_document":continue
    current=data.decode("utf-8");original=(backup/item["path"]).read_text()
    for name in proper_names:current=current.replace(name,"")
    visible=re.sub(r'\]\([^)]*\)',']()',current)
    visible=re.sub(r'id="[^"]*"','id=""',visible)
    remaining=len(vietnamese.findall(visible))
    before=nums(original);after=nums(current)
    reports.append(dict(path=item["path"],remaining_vietnamese_glyphs=remaining,
        changed=hashlib.sha256(data).hexdigest()!=item["original_sha256"],
        original_sha256=item["original_sha256"],current_sha256=hashlib.sha256(data).hexdigest(),
        numeric_tokens_removed=dict(before-after),numeric_tokens_added=dict(after-before),
        link_targets_removed=dict(links(original)-links(current)),
        inline_literals_removed=dict(inline(original)-inline(current))))
out=dict(intent="language and preservation audit only; not robot safety qualification",
         current_documents=reports,immutable_originals_changed=immutable_changed,
         completed_by_glyph_scan=sum(r["remaining_vietnamese_glyphs"]==0 for r in reports),
         total_current_documents=len(reports))
p=folder/("language_audit_"+str(time.monotonic_ns())+".json")
p.write_text(json.dumps(out,indent=2))
print(json.dumps(dict(report=str(p.relative_to(root)),completed_by_glyph_scan=out["completed_by_glyph_scan"],
    total=out["total_current_documents"],immutable_originals_changed=immutable_changed,
    translated_with_numeric_warnings=[r["path"] for r in reports if not r["remaining_vietnamese_glyphs"] and (r["numeric_tokens_removed"] or r["numeric_tokens_added"])],
    translated_with_link_warnings=[r["path"] for r in reports if not r["remaining_vietnamese_glyphs"] and r["link_targets_removed"]]),indent=2))
