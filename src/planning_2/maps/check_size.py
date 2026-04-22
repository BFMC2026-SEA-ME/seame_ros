import matplotlib.pyplot as plt
import matplotlib.image as mpimg
from pathlib import Path

image_path = Path(__file__).with_name("lab_track.png")

# 이미지 불러오기
img = mpimg.imread(image_path)

# 클릭 이벤트 함수
def onclick(event):
    if event.xdata is not None and event.ydata is not None:
        x = int(event.xdata)
        y = int(event.ydata)
        print(f"Clicked at: x={x}, y={y}")

# 이미지 출력
fig, ax = plt.subplots()
ax.imshow(img)
ax.set_title("Click on the image")
cid = fig.canvas.mpl_connect('button_press_event', onclick)

plt.show()
