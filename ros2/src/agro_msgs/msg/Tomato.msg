# One detected tomato (camera frame of the parent TomatoArray header)
string cls                     # raw model class, e.g. "b_fully_ripened"
string kind                    # "tomato" (b_*) or "cherry" (l_*)
string ripeness                # "fully_ripened" | "half_ripened" | "green"
bool ripe                      # true = harvest candidate (fully_ripened)
float32 confidence             # 0..1
uint32 u                       # mask centroid, pixels
uint32 v
bool has_depth                 # false -> position/distance/diameter are invalid
geometry_msgs/Point position   # m, mask centroid on the front surface of the fruit
float32 distance               # m, median depth over the eroded mask
float32 diameter               # m, approximate (mask width * depth / fx)
