"""Apply measured loader geometry without rewriting unrelated tractor XML."""
import argparse
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
from .geometry import ROOT,apply_calibration


def calibrated_text(source):
    tree=ET.fromstring(source)
    model=tree.find("world/model[@name='simple_tractor']")
    report=apply_calibration(model)
    pattern=r'<model name="simple_tractor">.*?</model>'
    match=re.search(pattern,source,re.S)
    if match is None:raise ValueError('Tractor model block not found')
    block=match.group()
    def serialize(node):
        node.tail=None
        ET.indent(node,space='  ',level=3)
        return ET.tostring(node,encoding='unicode').rstrip()
    for name in ('loader_mount','loader_boom'):
        value=serialize(model.find(f"link[@name='{name}']"))
        block,n=re.subn(r'<link name="'+name+r'">.*?</link>',lambda _:value,block,count=1,flags=re.S)
        if n!=1:raise ValueError('Loader link missing: '+name)
    block=re.sub(r'\s*<frame name="(?:vehicle_reference|loader_pin_[A-Z])"[^>]*>.*?</frame>','',block,flags=re.S)
    block=re.sub(r'\s*<plugin name="bale_sim::LoaderCylinderVisuals".*?</plugin>','',block,flags=re.S)
    block=re.sub(r'\s*<!-- Measured 2026-10-27 pins; fixed chassis reference; visual-only cylinders\. -->','',block)
    additions=[n for n in model if (n.tag=='frame' and (n.get('name')=='vehicle_reference' or n.get('name','').startswith('loader_pin_'))) or n.get('name')=='bale_sim::LoaderCylinderVisuals']
    block=block[:-len('</model>')].rstrip()+'\n      <!-- Measured 2026-10-27 pins; fixed chassis reference; visual-only cylinders. -->\n      '+'\n      '.join(serialize(n) for n in additions)+'\n    </model>'
    return source[:match.start()]+block+source[match.end():],report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=ROOT/'worlds/simple_tractor.sdf')
    group=p.add_mutually_exclusive_group(required=True)
    group.add_argument('--output',type=Path)
    group.add_argument('--in-place',action='store_true')
    p.add_argument('--report',type=Path)
    args=p.parse_args()
    contents,report=calibrated_text(args.source.read_text())
    (args.source if args.in_place else args.output).write_text(contents)
    if args.report:args.report.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
