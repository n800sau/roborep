// =====================================================================
// Two-Hole (300mm) Y-Bracket to VESA 75x75 / 100x100 Adapter
// Modular 3-Piece Design for 180mm (18cm) Diameter Circular Build Plate
// =====================================================================

// --- 1. SELECT PARTS TO RENDER / EXPORT ---
// List any of: "center_hub", "left_wing", "right_wing"
parts_to_render = [
	"center_hub",
	"left_wing",
	"right_wing"
];

// --- 2. MOUNTING & BED CONSTRAINTS ---
bed_diameter     = 180.0; // Circular build plate diameter (mm)
top_hole_spacing = 300.0; // Center-to-center distance between the 2 top holes (mm)
top_hole_y       = 55.0;  // Vertical Y offset of the 2 top holes above VESA center (mm)
sony_bolt_d      = 8.5;   // 8.5mm for M8 bolts, 6.5mm for M6 bolts
sony_washer_d    = 18.0;  // Flat spotface diameter for washer/bolt head

// --- 3. STRUCTURAL & JOINT DIMENSIONS ---
plate_thick      = 5.5;   // Main plate thickness (mm)
rib_height       = 4.5;   // Stiffening rib height on front face (mm)
rib_width        = 10.5;  // Stiffening rib width (mm)
ear_radius       = 16.0;  // Outer radius around each of the 2 top holes (mm)
joint_x          = 62.0;  // X position of left/right splice joints (ear tips stay inside r=88 of the 180mm bed)
joint_gap        = 1.0;   // Gap between wing teeth and hub ear at the joint plane (mm)
tooth_len        = 14.0;  // Finger engagement length in X (mm)
tooth_w          = 11.2;   // Finger width along Y (mm)
tooth_gap        = 10.0;  // Clear gap between adjacent hub teeth (mm)
tooth_h          = 9.0;   // Finger height in Z - taller than plate for bolt edge distance
m3_bolt_d        = 3.8;   // M3 bolt clearance hole diameter (hub teeth)
m3_insert_od     = 4.5;   // M3 heat-set insert outer diameter (mm) - match your insert spec
m3_insert_len    = 5.6;   // M3 insert length (mm), pressed into wing teeth along Y
m4_insert_od     = 6;   // M4 heat-set insert outer diameter (mm) - match your insert spec
m4_insert_len    = 5.0;   // M4 insert length (mm), pressed into back face

// --- 4. VESA 75x75 & 100x100 SETTINGS (M4) ---
vesa_hole_d      = 4.5;   // M4 clearance hole diameter

$fn = 64;

module arm_plate(p1, p2, d1, d2, h) {
hull() {
translate([p1[0], p1[1], 0]) cylinder(h = h, d = d1);
translate([p2[0], p2[1], 0]) cylinder(h = h, d = d2);
}
}

module rib_bar(p1, p2, w, h) {
hull() {
translate([p1[0], p1[1], 0]) cylinder(h = h, d = w);
translate([p2[0], p2[1], 0]) cylinder(h = h, d = w);
}
}

module m4_insert_hole(x, y, total_h) {
translate([x, y, -0.1]) {
cylinder(h = total_h + 0.2, d = vesa_hole_d);
cylinder(h = m4_insert_len + 0.1, d = m4_insert_od);
}
}

module wing_piece(side = -1) {
// side = -1 for left wing (-150mm hole), +1 for right wing (+150mm hole)
// Comb joint at x = side*joint_x: meshing teeth (tooth_gap apart) clamped by
// M4 bolts running along Y through the whole tooth row - prints without supports.
hx = side * (top_hole_spacing / 2);
hy = top_hole_y;
jx = side * joint_x;
strut_up = [jx + side * 20, 36];
strut_lo = [jx + side * 28, -38];

difference() {
    union() {
        // Outer mounting ear at +/-150mm
        translate([hx, hy, 0]) cylinder(h = plate_thick, d = ear_radius * 2);

        // Struts from outer ear to the splice base
        arm_plate([hx, hy], strut_up, ear_radius * 1.85, 24, plate_thick);
        arm_plate([hx, hy], strut_lo, ear_radius * 1.85, 24, plate_thick);

        // Splice teeth meshing with the hub teeth (centred in the gaps)
        for (cy = [-12, 0])
            translate([jx + side * (joint_gap + tooth_len / 2), cy, 0])
                linear_extrude(height = tooth_h)
                    square([tooth_len, tooth_w], center = true);

        // Splice base outboard of the teeth
        translate([jx + side * (joint_gap + tooth_len + 11), 2, 0])
            linear_extrude(height = plate_thick)
                square([22, 92], center = true);

        // Stiffening ribs on front face
        translate([0, 0, plate_thick - 0.01]) {
            rib_bar([hx, hy], strut_up, rib_width, rib_height);
            rib_bar([hx, hy], strut_lo, rib_width, rib_height);
        }
    }

    // Sony bracket mounting hole + washer spotface at +/-150mm
    translate([hx, hy, -0.1]) {
        cylinder(h = plate_thick + rib_height + 0.5, d = sony_bolt_d);
        translate([0, 0, plate_thick + 0.1])
            cylinder(h = rib_height + 0.5, d = sony_washer_d);
    }

    // M3 insert pockets in the teeth - W1 opens -Y, W2 opens +Y so each short
    // M3 bolt (from opposite row ends) passes a hub tooth then threads an insert
    translate([side * 70, -16.1, tooth_h / 2])
        rotate([-90, 0, 0])
            cylinder(h = m3_insert_len + 0.2, d = m3_insert_od);
    translate([side * 70, 4.1, tooth_h / 2])
        rotate([90, 0, 0])
            cylinder(h = m3_insert_len + 0.2, d = m3_insert_od);
}
}

// Right-side joint: base ear + meshing teeth; mirrored for the left side
module hub_joint_right() {
// Base ear: butt face at x = joint_x
linear_extrude(height = plate_thick)
translate([53, 7.5]) square([18, 75], center = true);

// Meshing teeth, taller than the plate
for (cy = [-24, 12])
    translate([joint_x + tooth_len / 2, cy, 0])
        linear_extrude(height = tooth_h)
            square([tooth_len, tooth_w], center = true);
}

module center_hub_piece() {
hub_size = 118.0;

difference() {
    union() {
        // Central VESA hub pad
        linear_extrude(height = plate_thick)
            offset(r = 10)
                offset(delta = -10)
                    square([hub_size, hub_size], center = true);

        // Left & right joint ears + meshing teeth
        hub_joint_right();
        mirror([1, 0, 0]) hub_joint_right();

        // VESA 100x100 perimeter stiffening ribs
        translate([0, 0, plate_thick - 0.01]) {
            rib_bar([-50, -50], [ 50, -50], rib_width, rib_height);
            rib_bar([ 50, -50], [ 50,  50], rib_width, rib_height);
            rib_bar([ 50,  50], [-50,  50], rib_width, rib_height);
            rib_bar([-50,  50], [-50, -50], rib_width, rib_height);
            rib_bar([-50,  50], [ 50, -50], rib_width * 0.8, rib_height);
            rib_bar([-50, -50], [ 50,  50], rib_width * 0.8, rib_height);
        }
    }

    // VESA 75x75mm M4 holes with back-side heat-set insert pockets
    for (x = [-37.5, 37.5], y = [-37.5, 37.5])
        m4_insert_hole(x, y, plate_thick + rib_height);

    // VESA 100x100mm M4 holes with back-side heat-set insert pockets
    for (x = [-50, 50], y = [-50, 50])
        m4_insert_hole(x, y, plate_thick + rib_height);

    // M3 bolt holes along Y through the meshing teeth
    for (side = [-1, 1])
        translate([side * 70, -4, tooth_h / 2])
            rotate([90, 0, 0])
                cylinder(h = 56, d = m3_bolt_d, center = true);
}
}

// Optional 180mm build plate outline ghost
if (len(parts_to_render) > 0)
    %cylinder(h = 0.4, r = bed_diameter / 2);

for (part = parts_to_render) {
    if (part == "left_wing") {
        wing_piece(-1);
    } else if (part == "right_wing") {
        wing_piece(1);
    } else if (part == "center_hub") {
        center_hub_piece();
    }
}