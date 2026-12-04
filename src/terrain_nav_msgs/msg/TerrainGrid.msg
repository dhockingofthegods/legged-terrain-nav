# Multi-layer 2.5D terrain grid (row-major [layer_idx * height * width + iy * width + ix])
std_msgs/Header header
float32 resolution
uint32 width
uint32 height
float64 origin_x
float64 origin_y
string[] layer_names
float32[] data
