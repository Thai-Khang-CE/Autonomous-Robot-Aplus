from pathlib import Path
import json,re,hashlib,subprocess,urllib.parse,time
root=Path.cwd();f=root/"ai/evidence/english_artifact_migration_20261209"
inv=json.loads((f/"inventory.json").read_text())
viet=re.compile("[ÀÁÂÃÈÉÊÌÍÒÓÔÕÙÚÝàáâãèéêìíòóôõùúýĂăĐđĨĩŨũƠơƯư\u1ea0-\u1ef9]")
names=["Nguyễn Văn Viết","Võ Tuấn Bình"]
def visible(t):
 for name in names:t=t.replace(name,"")
 t=re.sub(r"\]\([^)]*\)","]()",t)
 t=re.sub(r'id="[^"]*"','id=""',t)
 return t
prose=[];preserved=[];exceptions=[];companions=[]
for r in inv:
 p=root/r["path"];data=p.read_bytes();sha=hashlib.sha256(data).hexdigest()
 if r["kind"]=="immutable_evidence_or_archived_source":
  preserved.append(dict(path=r["path"],sha256=sha,unchanged=sha==r["original_sha256"]))
  if p.suffix!=".md":continue
  p=p.with_name(p.stem+".en.md");data=p.read_bytes()
  assert r["original_sha256"] in data.decode().splitlines()[0]
  companions.append(dict(path=str(p.relative_to(root)),sha256=hashlib.sha256(data).hexdigest(),original_path=r["path"]))
 elif r["kind"]!="current_document":continue
 t=visible(data.decode())
 for n,l in enumerate(t.splitlines(),1):
  if viet.search(l):
   if (l.startswith("anchor=") and "Chốt kiểm định" in l) or (l.startswith("assert ") and "Cập nhật hiện hành" in l):
    exceptions.append(dict(path=str(p.relative_to(root)),line=n,reason="Verbatim historical Python string identifier; explanatory English comment retained."))
   else:prose.append(dict(path=str(p.relative_to(root)),line=n,text=l[:250]))
tracked=subprocess.check_output(["git","diff","--name-only","-z"]).decode().split("\0")
allowed={r["path"] for r in inv if r["kind"]=="current_document"}|{"AGENTS.md"}
unexpected=[p for p in tracked if p and p not in allowed]
result=dict(purpose="Artifact-language migration verification, not new robot safety qualification",
 current_documents=sum(r["kind"]=="current_document" for r in inv),english_historical_companions=len(companions),
 immutable_records=len(preserved),immutable_changed=[r for r in preserved if not r["unchanged"]],
 untranslated_prose_findings=prose,verbatim_data_exceptions=exceptions,
 unexpected_tracked_changes=unexpected,runtime_source_changed=bool(subprocess.check_output(["git","diff","--name-only","--","ai/src","ai/scripts","ai/tests","src","ai/configs",".gitattributes"]).strip()),
 companions=companions)
p=f/("final_language_verification_"+str(time.monotonic_ns())+".json")
p.write_text(json.dumps(result,indent=2))
print(json.dumps({k:v for k,v in result.items() if k!="companions"},indent=2))
print("record",p.relative_to(root))
