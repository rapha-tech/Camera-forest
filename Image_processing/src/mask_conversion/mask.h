// mask format specification used on the ESP32-P4

#define N_LINES 16384
#define N_MASKS 168
#define N_TILES 56

typedef struct {
    uint32_t x_start : 11; // 0...1155 (tile-local)
    uint32_t y_start : 10; // 0...991  (tile-local)
    uint32_t length  : 11; // 1...1156
} line_t; // 4 bytes per line

typedef struct {
    uint32_t line_offset; // index into the tile's global line array (could fit in 65 536 -> to be tested)
    uint16_t n_lines; // in theory could be more than 992 and with a maximum of 573 376, let's cap it to 65 536
    uint16_t tree_id; // id of the tree
} mask_t; // 8 bytes per tree

typedef struct {
    uint16_t mask_offset; // index into the tile's global mask array
    uint16_t n_masks; // limit to 65 536 masks per tile
} tile_t; // 4 bytes per tile

line_t lines[N_LINES];
mask_t masks[N_MASKS];
tile_t tiles[N_TILES];