// =====================================================================
// Two-Hole (300mm) Y-Bracket to VESA 75x75 / 100x100 Adapter
// Modular 3-Piece Design for 180mm (18cm) Diameter Circular Build Plate
// =====================================================================

// --- 1. SELECT PART TO RENDER / EXPORT ---
// Options: "center_hub", "left_wing", "right_wing", "all_preview"
//part_to_render   = "left_wing";
//part_to_render   = "right_wing";
//part_to_render   = "center_hub";
part_to_render   = "all_preview";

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
joint_gap        = 1.0;   // Gap between wing tab and hub ear at the joint plane (mm)
joint_bolt_d     = 4.5;   // M4 through-bolt holes for joining wings to center hub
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
// Butt joint at x = side*joint_x: the tab stops at the joint plane and the
// raised top pad laps over the hub ear; M4 screws clamp through the pad.
hx = side * (top_hole_spacing / 2);
hy = top_hole_y;
jx = side * joint_x;
jy_top = 34.0;
jy_bot = -18.0;
tab_x = jx + side * 16;
pad_t = 4.0;

difference() {
    union() {
        // Outer mounting ear at +/-150mm
        translate([hx, hy, 0]) cylinder(h = plate_thick, d = ear_radius * 2);

        // Struts from outer ear to the splice tab (end clear of the joint plane)
        arm_plate([hx, hy], [tab_x, 30], ear_radius * 1.85, 24, plate_thick);
        arm_plate([hx, hy], [tab_x, -14], ear_radius * 1.85, 24, plate_thick);

        // Splice tab: inner face joint_gap away from the hub ear at the joint plane
        translate([jx + side * (joint_gap + 14), 7, 0])
            linear_extrude(height = plate_thick)
                square([28, 78], center = true);

        // Top splice pad laps over the hub ear (z = plate_thick .. plate_thick+pad_t)
        translate([jx + side * 2, 8, plate_thick])
            linear_extrude(height = pad_t)
                square([32, 72], center = true);

        // Stiffening ribs on front face (kept clear of the joint plane)
        translate([0, 0, plate_thick - 0.01]) {
            rib_bar([hx, hy], [tab_x, 30], rib_width, rib_height);
            rib_bar([hx, hy], [tab_x, -14], rib_width, rib_height);
            rib_bar([jx + side * 12, 30], [jx + side * 12, -14], rib_width, rib_height);
        }
    }

    // Sony bracket mounting hole + washer spotface at +/-150mm
    translate([hx, hy, -0.1]) {
        cylinder(h = plate_thick + rib_height + 0.5, d = sony_bolt_d);
        translate([0, 0, plate_thick + 0.1])
            cylinder(h = rib_height + 0.5, d = sony_washer_d);
    }

    // M4 bolt clearance holes through the top splice pad
    for (jy = [jy_top, jy_bot]) {
        translate([jx - side * 7, jy, plate_thick - 0.1])
            cylinder(h = pad_t + 0.2, d = joint_bolt_d);
    }
}
}

// Right-side splice ear; butt face at x = joint_x, mirrored for the left side
module hub_ear_right() {
linear_extrude(height = plate_thick)
translate([53, 7.5]) square([18, 75], center = true);
}

module center_hub_piece() {
hub_size = 118.0;
jx = joint_x;
jy_top = 34.0;
jy_bot = -18.0;

difference() {
    union() {
        // Central VESA hub pad
        linear_extrude(height = plate_thick)
            offset(r = 10)
                offset(delta = -10)
                    square([hub_size, hub_size], center = true);

        // Left & right splice ears ending flush at the joint plane x = +/-joint_x
        hub_ear_right();
        mirror([1, 0, 0]) hub_ear_right();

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

    // Clear hub ribs under the wing splice pads (x +/-[46..64], y -32..47)
    for (side = [-1, 1])
        translate([side * (joint_x - 7) - 9, -32, plate_thick - 0.05])
            cube([18, 79, rib_height + 0.25]);

    // VESA 75x75mm M4 holes with back-side heat-set insert pockets
    for (x = [-37.5, 37.5], y = [-37.5, 37.5])
        m4_insert_hole(x, y, plate_thick + rib_height);

    // VESA 100x100mm M4 holes with back-side heat-set insert pockets
    for (x = [-50, 50], y = [-50, 50])
        m4_insert_hole(x, y, plate_thick + rib_height);

    // M4 splice holes + heat-set insert pockets joining left & right wings
    for (side = [-1, 1], jy = [jy_top, jy_bot]) {
        m4_insert_hole(side * (joint_x - 7), jy, plate_thick + rib_height);
    }
}
}

// Optional 180mm build plate outline ghost in preview mode
if (part_to_render == "all_preview") {
%cylinder(h = 0.4, r = bed_diameter / 2);
wing_piece(-1);
wing_piece(1);
center_hub_piece();
} else if (part_to_render == "left_wing") {
translate([-100, 25, 0]) {
%cylinder(h = 0.4, r = bed_diameter / 2);
}
wing_piece(-1);
} else if (part_to_render == "right_wing") {
translate([100, 25, 0]) {
%cylinder(h = 0.4, r = bed_diameter / 2);
}
wing_piece(1);
} else if (part_to_render == "center_hub") {
%cylinder(h = 0.4, r = bed_diameter / 2);
center_hub_piece();
}