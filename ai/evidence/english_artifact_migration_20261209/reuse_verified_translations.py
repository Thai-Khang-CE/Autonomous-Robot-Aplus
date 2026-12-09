from pathlib import Path
import re,json,hashlib,time
root=Path.cwd();folder=root/"ai/evidence/english_artifact_migration_20261209"
backup=Path("/home/nvviet05/robot_aplus_ws/verification_artifacts/english_artifact_migration_20261209/originals")
inventory=json.loads((folder/"inventory.json").read_text())
vi=re.compile("[\u0102\u0103\u0110\u0111\u01A0\u01A1\u01AF\u01B0\u1EA0-\u1EF9]")
fence=chr(96)*3
def parts(text):
 blocks=[p.strip() for p in text.split("\n\n") if p.strip()]
 merged=[];anchor=""
 for block in blocks:
  if re.fullmatch(r'<a\s+id="[^"]*"\s*></a>',block):
   anchor+=block+"\n";continue
  merged.append(anchor+block);anchor=""
 if anchor:merged.append(anchor.strip())
 return merged
def visible(text):
 text=re.sub(r'\]\([^)]*\)',']()',text)
 return re.sub(r'id="[^"]*"','id=""',text)
def is_heading(text):
 return re.sub(r'<a\s+id="[^"]*"\s*></a>\s*','',text).lstrip().startswith("#")
def key(text):return re.sub(r"\s+"," ",text).strip()
corpus={};eligible=[]
for item in inventory:
 if item["kind"]!="current_document":continue
 current=(root/item["path"]).read_text()
 if vi.search(visible(current)):continue
 before=parts((backup/item["path"]).read_text());after=parts(current)
 if len(before)!=len(after):continue
 if any(is_heading(a)!=is_heading(b) or a.count(fence)!=b.count(fence) for a,b in zip(before,after)):continue
 eligible.append(item["path"])
 for a,b in zip(before,after):corpus.setdefault(key(a),dict(english=b,source_document=item["path"]))
manual_path=folder/"historical_paragraph_translations.json"
manual=json.loads(manual_path.read_text()) if manual_path.exists() else {}
pending={};done=[]
for item in inventory:
 if item["kind"]!="immutable_evidence_or_archived_source" or Path(item["path"]).suffix!=".md":continue
 source=root/item["path"];target=source.with_name(source.stem+".en.md")
 if target.exists():continue
 assembled=[];missing=[]
 for paragraph in parts(source.read_text()):
  k=key(paragraph)
  digest=hashlib.sha256(k.encode()).hexdigest()
  if digest in manual:assembled.append(manual[digest])
  elif k in corpus:assembled.append(corpus[k]["english"])
  elif not vi.search(paragraph):assembled.append(paragraph)
  else:
   digest=hashlib.sha256(k.encode()).hexdigest()
   pending.setdefault(digest,dict(source_paragraph=paragraph,paths=[],words=len(paragraph.split())))["paths"].append(item["path"])
   missing.append(digest)
 if not missing:
  with target.open("x") as f:
   f.write("<!-- English translation; original record unchanged. Source: "+item["path"]+"; SHA256: "+item["original_sha256"]+" -->\n\n"+"\n\n".join(assembled)+"\n")
  done.append(str(target.relative_to(root)))
work=backup.parent/"pending_english_fragments.json"
work.write_text(json.dumps(pending,indent=2))
result=dict(intent="reuse full English translations only for exact matching original paragraphs",
 eligible_current_documents=eligible,corpus_paragraph_count=len(corpus),new_complete_companions=done,
 unique_pending_paragraphs=len(pending),unique_pending_words=sum(p["words"] for p in pending.values()),
 pending_source_data_path=str(work),immutable_originals_modified=False)
out=folder/("translation_reuse_"+str(time.monotonic_ns())+".json")
out.write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
