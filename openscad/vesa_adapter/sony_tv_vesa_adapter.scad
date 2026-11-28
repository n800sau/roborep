// =====================================================================
// Two-Hole (300mm) Y-Bracket to VESA 75x75 / 100x100 Adapter
// Modular 3-Piece Design for 180mm (18cm) Diameter Circular Build Plate
// =====================================================================

// --- 1. SELECT PART TO RENDER / EXPORT ---
// Options: "center_hub", "left_wing", "right_wing", "all_preview"
part_to_render   = "center_hub";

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
joint_bolt_d     = 4.5;   // M4 through-bolt holes for joining wings to center hub
joint_nut_af     = 7.2;   // M4 hex nut width across flats (mm)
joint_nut_depth  = 3.4;   // Captive M4 hex nut pocket depth (mm)

// --- 4. VESA 75x75 & 100x100 SETTINGS (M4) ---
vesa_hole_d      = 4.5;   // M4 clearance hole diameter
m4_nut_af        = 7.2;   // M4 hex nut width across flats (mm)
m4_nut_depth     = 3.4;   // Captive hex-nut pocket depth on back face (mm)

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

module m4_nut_hole(x, y, total_h) {
translate([x, y, -0.1]) {
cylinder(h = total_h + 0.2, d = vesa_hole_d);
cylinder(h = m4_nut_depth + 0.1, d = m4_nut_af / cos(30), $fn = 6);
}
}

module wing_piece(side = -1) {
// side = -1 for left wing (-150mm hole), +1 for right wing (+150mm hole)
hx = side * (top_hole_spacing / 2);
hy = top_hole_y;
jx = side * joint_x;
jy_top = 34.0;
jy_bot = -18.0;

difference() {
    union() {
        // Outer mounting ear at +/-150mm
        translate([hx, hy, 0]) cylinder(h = plate_thick, d = ear_radius * 2);

        // Strut from outer ear to upper splice tab
        arm_plate([hx, hy], [jx, jy_top], ear_radius * 1.85, 22, plate_thick);

        // Strut from outer ear to lower splice tab
        arm_plate([hx, hy], [jx, jy_bot], ear_radius * 1.85, 22, plate_thick);

        // Splice tab bridging across joint_x so two M4 bolts clamp it securely
        arm_plate([jx - side * 12, jy_top], [jx + side * 12, jy_top], 22, 22, plate_thick);
        arm_plate([jx - side * 12, jy_bot], [jx + side * 12, jy_bot], 22, 22, plate_thick);
        arm_plate([jx, jy_top], [jx, jy_bot], 20, 20, plate_thick);

        // Stiffening ribs on front face
        translate([0, 0, plate_thick - 0.01]) {
            rib_bar([hx, hy], [jx, jy_top], rib_width, rib_height);
            rib_bar([hx, hy], [jx, jy_bot], rib_width, rib_height);
            rib_bar([jx, jy_top], [jx, jy_bot], rib_width, rib_height);
        }
    }

    // Sony bracket mounting hole + washer spotface at +/-150mm
    translate([hx, hy, -0.1]) {
        cylinder(h = plate_thick + rib_height + 0.5, d = sony_bolt_d);
        translate([0, 0, plate_thick + 0.1])
            cylinder(h = rib_height + 0.5, d = sony_washer_d);
    }

    // Two M4 splice holes on the inner tab to bolt to center_hub
    for (jy = [jy_top, jy_bot]) {
        translate([jx + side * 4, jy, -0.1])
            cylinder(h = plate_thick + 0.2, d = joint_bolt_d);
    }
}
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

        // Left & right splice ears extending out to +/-86mm (still well within 180mm circle)
        for (side = [-1, 1]) {
            arm_plate([side * 45, jy_top], [side * (jx + 6), jy_top], 24, 22, plate_thick);
            arm_plate([side * 45, jy_bot], [side * (jx + 6), jy_bot], 24, 22, plate_thick);
            arm_plate([side * (jx + 4), jy_top], [side * (jx + 4), jy_bot], 20, 20, plate_thick);
        }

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

    // VESA 75x75mm M4 holes with back-side captive hex nuts
    for (x = [-37.5, 37.5], y = [-37.5, 37.5])
        m4_nut_hole(x, y, plate_thick + rib_height);

    // VESA 100x100mm M4 holes with back-side captive hex nuts
    for (x = [-50, 50], y = [-50, 50])
        m4_nut_hole(x, y, plate_thick + rib_height);

    // M4 splice holes + captive hex nuts joining left & right wings
    for (side = [-1, 1], jy = [jy_top, jy_bot]) {
        m4_nut_hole(side * (jx + 4), jy, plate_thick);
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