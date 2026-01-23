# click_nodes.py
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import json

IMG_PATH = "lab_map.png"  

img = mpimg.imread(IMG_PATH)
H, W = img.shape[0], img.shape[1]

plt.figure(figsize=(10, 7))
plt.imshow(img)
plt.title("Click centerline points in driving order. Press Enter to finish.")
pts = plt.ginput(n=-1, timeout=0)
plt.close()

nodes_px = [{"px": float(x), "py": float(y)} for x, y in pts]
with open("nodes_px.json", "w") as f:
    json.dump({"image_h": H, "image_w": W, "nodes": nodes_px}, f, indent=2)

print(f"Saved nodes_px.json ({len(nodes_px)} points), image size = {W}x{H}")
