import cv2
import yaml
import numpy as np

# ==========================================
# 1. 설정 (사용자님 파일명과 기존 해상도 입력)
# ==========================================
input_image = "Track3.pgm"       # 원본 이미지 파일명
original_resolution = 0.002125   # 원본 해상도 (사용자님이 쓰던 값)
target_resolution = 0.02         # 목표 해상도 (Nav2 표준: 2cm)

# ==========================================
# 2. 계산 및 리사이징
# ==========================================
print(f"🔄 지도 최적화 시작: {input_image}")

# 이미지 읽기
img = cv2.imread(input_image, cv2.IMREAD_GRAYSCALE)
if img is None:
    print("❌ 이미지를 찾을 수 없습니다! 파일명을 확인하세요.")
    exit()

height, width = img.shape
print(f"   원본 크기: {width} x {height} 픽셀")
print(f"   원본 물리 크기: {width * original_resolution:.2f}m x {height * original_resolution:.2f}m")

# 축소 비율 계산 (목표 해상도 / 원본 해상도)
scale_factor = original_resolution / target_resolution
new_width = int(width * scale_factor)
new_height = int(height * scale_factor)

# 이미지 리사이징 (보간법 사용)
resized_img = cv2.resize(img, (new_width, new_height), interpolation=cv2.INTER_AREA)

print(f"   변경 크기: {new_width} x {new_height} 픽셀")
print(f"   변경 물리 크기: {new_width * target_resolution:.2f}m x {new_height * target_resolution:.2f}m (동일해야 함)")

# ==========================================
# 3. 파일 저장 (optimized_map)
# ==========================================
output_image = "map2.pgm"
output_yaml = "map2.yaml"

# 이미지 저장
cv2.imwrite(output_image, resized_img)
print(f"✅ 최적화된 이미지 저장 완료: {output_image}")

# YAML 파일 작성
yaml_content = {
    'image': output_image,
    'mode': 'trinary',
    'resolution': target_resolution, # 0.05로 설정됨
    'origin': [0.0, 0.0, 0.0],       # 원점 유지
    'negate': 0,
    'occupied_thresh': 0.65,
    'free_thresh': 0.196
}

with open(output_yaml, 'w') as f:
    yaml.dump(yaml_content, f, sort_keys=False)
    
print(f"✅ 최적화된 YAML 저장 완료: {output_yaml}")
print("🚀 이제 Nav2를 실행하면 바로 됩니다!")