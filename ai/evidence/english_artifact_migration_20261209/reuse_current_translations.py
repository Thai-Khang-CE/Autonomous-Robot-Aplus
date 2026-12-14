from pathlib import Path
import runpy,contextlib,io,json,hashlib,time
root=Path.cwd();folder=root/"ai/evidence/english_artifact_migration_20261209"
with contextlib.redirect_stdout(io.StringIO()):
 state=runpy.run_path(str(folder/"reuse_verified_translations.py"))
reserved=set()
for name in ["job_a03.json","job_b02.json"]:
 for row in json.loads((folder/name).read_text()):reserved.add(row["path"])
for row in json.loads((folder/"doc_translation_batch_3.json").read_text())[:5]:reserved.add(row["path"])
inventory=state["inventory"];corpus=state["corpus"];manual=state["manual"]
vi=state["vi"];parts=state["parts"];key=state["key"];visible=state["visible"]
completed=[]
for row in inventory:
 if row["kind"]!="current_document" or row["path"] in reserved:continue
 path=root/row["path"];before=path.read_bytes()
 if hashlib.sha256(before).hexdigest()!=row["original_sha256"]:continue
 if not vi.search(visible(before.decode())):continue
 translated=[];missing=False
 for paragraph in parts(before.decode()):
  normalized=key(paragraph);digest=hashlib.sha256(normalized.encode()).hexdigest()
  if digest in manual:translated.append(manual[digest])
  elif normalized in corpus:translated.append(corpus[normalized]["english"])
  elif not vi.search(visible(paragraph)):translated.append(paragraph)
  else:missing=True;break
 if missing:continue
 after="\n\n".join(translated)+"\n"
 if vi.search(visible(after)):continue
 path.write_text(after)
 completed.append(dict(path=row["path"],original_sha256=row["original_sha256"],
   translated_sha256=hashlib.sha256(after.encode()).hexdigest(),
   method="exact original-paragraph reuse only; no guessed translation"))
report=dict(completed=completed,reserved_paths_not_modified=sorted(reserved))
p=folder/("auto_current_translation_"+str(time.monotonic_ns())+".json")
p.write_text(json.dumps(report,indent=2))
print(json.dumps(dict(new_completed=[r["path"] for r in completed],count=len(completed)),indent=2))
