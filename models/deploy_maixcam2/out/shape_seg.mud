[basic]
type = axmodel
model_npu  = shape_seg_npu.axmodel
model_vnpu = shape_seg_vnpu.axmodel

[extra]
model_type = yolo11
type = seg
input_type = rgb
labels = cylinder, cube, cuboid, tri_prism, pent_prism, hex_prism, cone, tetrahedron, sphere

input_cache = true
output_cache = true
input_cache_flush = false
output_cache_inval = true

mean = 0,0,0
scale = 0.00392156862745098, 0.00392156862745098, 0.00392156862745098
