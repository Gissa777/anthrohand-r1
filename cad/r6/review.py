"""Reduced review assembly for the desktop importer. Full assembly remains separate."""
from frame import out,cq
import json
items=[]
for n in ['forearm_frame','zh','controller','bundles']:
 items.extend(cq.importers.importStep(str(out/(n+'.step'))).vals())
s=cq.Compound.makeCompound(items)
print(len(s.Solids()),s.isValid(),flush=True)
s.exportStep(str(out/'drive_review.step'))
