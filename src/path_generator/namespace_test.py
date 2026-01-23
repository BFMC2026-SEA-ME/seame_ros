import xml.etree.ElementTree as ET

GRAPHML = "../map/lab/lab_track_v1.graphml"
NS = "http://graphml.graphdrawing.org/xmlns"

tree = ET.parse(GRAPHML)
root = tree.getroot()
graph = root.find(f"{{{NS}}}graph")

print("namespaced edges:", len(graph.findall(f"{{{NS}}}edge")))
print("no-namespace edges:", len(graph.findall("edge")))
