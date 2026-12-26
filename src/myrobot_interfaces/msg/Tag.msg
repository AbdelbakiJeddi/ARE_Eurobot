# One ArUco tag seen in a picture
int32 id
string kind              # from tags.yaml: "table" or "stone"
float32 size             # side of the black square [m]
# Pixels x0 y0 x1 y1 x2 y2 x3 y3: the tag's own top left, top right, bottom right, bottom left
float32[8] corners
