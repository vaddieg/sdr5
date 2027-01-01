// Upright pocket enclosure + printable 5 mm-shaft knob for Mini ESP32-C5.
// Designed from docs/x-z-real-size.png and docs/with-axes.png.
//
// Coordinate system (assembled upright orientation):
//   X : width  (0 .. W, default 50 mm)
//   Y : depth  (0 .. D, default 20 mm; Y=0 is front LCD face, Y=D is back)
//   Z : height (0 .. H, default 65 mm; Z=0 is bottom, Z=H is top knob face)
//
// part = "both"     : front, back, and knob laid flat on the print bed (default)
// part = "front"    : front shell (LCD face), flat on bed
// part = "back"     : back shell (screw entry), flat on bed
// part = "knob"     : printable knurled knob for 5 mm EC11 shaft
// part = "assembly" : assembled upright preview (translucent front + device ghost)

part = "both";
show_device = false;  // set true in "assembly" view to inspect component fit

/* [Overall envelope] */
W = 52;
D = 20;
H = 70;
wall = 1.7;
front_t = 2;
back_t = 2;
corner_r = 3;
split_y = D / 2;
seam_gap = 0.2;
front_max_y = split_y - seam_gap / 2;
back_min_y = split_y + seam_gap / 2;

/* [M2 corner screws: inserted from back (Y=D) into front bosses] */
screw_points = [[4.5, 5], [45.5, 5], [4.5, 51], [45.5, 65]];
boss_d = 4.6;
pilot_d = 2.0;        // front blind pilot hole
screw_d = 2.6;        // back clearance hole
head_d = 4.0;         // back countersink/counterbore
head_depth = 4.6;
boss_base_d = head_d + 2*wall; // wide base at the inner back wall

/* [Front X-Z 280x240 LCD window] */
win_cx = 27.5;
win_cz = 31;
win_w = 34;
win_h = 29;
win_r = 2;
bezel = 0.8;

/* [LCD board support pillars: 2 mm high, for short screws] */
pillars_cx = win_cx - 1.5;
screen_pillar_h = 2.0;
screen_pillar_d = 3.8;
screen_hole_d = 1.9;         // blind short-screw holes
screen_hole_blind = 0.0;     // material left at the inner-front end
screen_hole_dx = 43.5;         // approximate hole spacing from screen.png
screen_hole_dz = 26;
screen_hole_points = [
    [pillars_cx-screen_hole_dx/2, win_cz-screen_hole_dz/2],
    [pillars_cx+screen_hole_dx/2, win_cz-screen_hole_dz/2],
    [pillars_cx-screen_hole_dx/2, win_cz+screen_hole_dz/2],
    [pillars_cx+screen_hole_dx/2, win_cz+screen_hole_dz/2]
];

/* [Top-face +Z sunk EC11 knob (5 mm shaft)] */
enc_cx = 16;
enc_cy = D / 2;
knob_d = 20;
knob_h = 14;
knob_protrusion = 1.0;  // top above Z=H (+Z)
button_travel = 1.0;    // downward axial clearance (-Z)
knob_radial_clear = 1.0;
knob_recess_d = knob_d + 2 * knob_radial_clear;
exposed_w = 14.4;       // through-Y opening width exposing both Y=0 and Y=D faces

knob_top_z = H + knob_protrusion;
knob_bottom_z = knob_top_z - knob_h;
recess_bottom_z = knob_bottom_z - button_travel;

/* [EC11 internal mounting shelf] */
ec11_bushing_d = 7.2;   // M7 threaded bushing
ec11_nut_h = 2.0; // nut counterbore depth in the knob
ec11_nut_d = 11;  // measured nut envelope; verify with calipers
ec11_nut_clear = 0.8; // print clearance around the nut envelope
ec11_shaft_len = 7.0; // nominal shaft length; bore uses the remaining depth
ec11_thread_d = 6.6;
ec11_thread_h = 5.0;
shelf_t = 2.0;
shelf_z = recess_bottom_z - shelf_t;
shelf_x1 = enc_cx + knob_recess_d / 2 + 2;

/* [Printable knob and diametral shaft bridge] */
shaft_d = 6.05;
shaft_tol = 0.0;        // nominal bore; add clearance if needed
thread_tol = 0.0;       // nominal thread bore; add clearance if needed
shaft_bore_h = knob_h - 1.5;
shaft_bridge_w = 0.8;   // draft; rib thickness across the diametral cut
shaft_bridge_h = shaft_bore_h-(ec11_nut_h+ec11_thread_h); // rest of bore
shaft_bridge_angle = 0; // rotate to align with the shaft cut
knurl_count = 32;
knurl_r = 0.45;

/* [Battery cradle (650 mAh) & side USB-C slot] */
bat_cx = 25;
bat_cz = 8;
bat_w = 34;
bat_h = 10;
bat_d = 6;
usb_z = 27;
usb_w = 9.5;             // along Y (straddles split_y)
usb_h = 3.5;              // along Z
usb_r = 1.5;

$fn = 48;
e = 0.02;

/* ---------- 2D & 3D helpers ---------- */
module rounded_rect_2d(w, h, r) {
    hull() for (x = [-w/2 + r, w/2 - r], y = [-h/2 + r, h/2 - r])
        translate([x, y]) circle(r = r);
}

// X-Z slab extruded along Y from y0 to y1
module xz_slab(w, h, r, y0, y1, cx, cz) {
    translate([cx, y0, cz])
        rotate([-90, 0, 0])
            linear_extrude(height = y1 - y0)
                rounded_rect_2d(w, h, r);
}

module case_slab(w, h, r, y0, y1) {
    xz_slab(w, h, r, y0, y1, W / 2, H / 2);
}

/* ---------- Shared cutouts ---------- */
module knob_recess_cutout() {
    // Circular pocket for the sunk knob + 1 mm downward button travel
    translate([enc_cx, enc_cy, recess_bottom_z])
        cylinder(d = knob_recess_d, h = H - recess_bottom_z + 0.5);
    // Through-Y exposure so the knob's knurled edge is accessible from both Y faces
    translate([enc_cx - exposed_w / 2, -0.5, recess_bottom_z])
        cube([exposed_w, D + 1.0, H - recess_bottom_z + 0.5]);
}

module usb_cutout() {
    translate([0 - 0.5, split_y+5.5, usb_z])
        rotate([0, 90, 0])
            linear_extrude(height = wall + 1.0)
                rounded_rect_2d(usb_w, usb_h, usb_r);
}

module ec11_shelf(y0, y1) {
    difference() {
        translate([wall - e, y0, shelf_z])
            cube([shelf_x1 - wall + e, y1 - y0, shelf_t]);
        translate([enc_cx, enc_cy, shelf_z - 0.1])
            cylinder(d = ec11_bushing_d, h = shelf_t + 0.2);
    }
}

// Curved arc-wall collar around the knob pocket, sealing the interior cavity
module knob_pocket_wall(y0, y1) {
    intersection() {
        case_slab(W, H, corner_r, y0, y1);
        translate([enc_cx, enc_cy, recess_bottom_z])
            cylinder(d = knob_recess_d + 2 * wall, h = H - recess_bottom_z);
    }
}

// Support pillars rise from the inner front face along +Y. Their X-Z
// positions match the four mounting holes in the rear board photo.
module screen_pillars() {
    for (p = screen_hole_points)
        translate([p[0], front_t, p[1]])
            rotate([-90, 0, 0])
                difference() {
                    cylinder(d = screen_pillar_d, h = screen_pillar_h);
                    // Blind hole opens at the rear; do not pierce the front wall.
                    translate([0, 0, screen_hole_blind])
                        cylinder(d = screen_hole_d,
                                 h = screen_pillar_h-screen_hole_blind+0.1);
                }
}

/* ---------- Printable enclosure halves ---------- */
module front_shell() {
    difference() {
        case_slab(W, H, corner_r, 0, front_max_y);
        case_slab(W - 2 * wall, H - 2 * wall, max(0.5, corner_r - wall),
                  front_t, front_max_y + 0.5);
    }
}

module back_shell() {
    difference() {
        case_slab(W, H, corner_r, back_min_y, D);
        case_slab(W - 2 * wall, H - 2 * wall, max(0.5, corner_r - wall),
                  back_min_y - 0.5, D - back_t);
    }
}

module front() {
    difference() {
        union() {
            front_shell();
            ec11_shelf(front_t, front_max_y);
            knob_pocket_wall(0, front_max_y);
            screen_pillars();
            // Screw bosses rising from the inner front face
            for (p = screw_points)
                translate([p[0], front_t - e, p[1]])
                    rotate([-90, 0, 0])
                        cylinder(d = boss_d, h = front_max_y - front_t + e);
        }
        knob_recess_cutout();
        usb_cutout();
        // Blind M2 pilot holes
        for (p = screw_points)
            translate([p[0], front_t + 0.5, p[1]])
                rotate([-90, 0, 0])
                    cylinder(d = pilot_d, h = front_max_y - front_t);
        // Front 280x240 LCD window + stepped exterior bezel
        xz_slab(win_w, win_h, win_r, -0.2, front_t + 0.2, win_cx, win_cz);
        xz_slab(win_w + 2 * bezel, win_h + 2 * bezel, win_r + bezel,
                -0.2, bezel, win_cx, win_cz);
    }
}

// Narrow at the parting plane and wide at the inner back wall. Clipping to
// the outer case keeps the flare inside the enclosure envelope.
module back_boss(p) {
    intersection() {
        case_slab(W, H, corner_r, back_min_y, D);
        translate([p[0], back_min_y, p[1]])
            rotate([-90, 0, 0])
                cylinder(d1 = boss_d, d2 = boss_base_d,
                         h = D-back_t-back_min_y+e);
    }
}

module back() {
    difference() {
        union() {
            back_shell();
            ec11_shelf(back_min_y, D - back_t);
            knob_pocket_wall(back_min_y, D);
            // Tapered screw bosses: wide at the inner back wall.
            for (p = screw_points)
                back_boss(p);
        }
        knob_recess_cutout();
        usb_cutout();
        // M2 clearance + counterbore from outer back face
        for (p = screw_points) {
            translate([p[0], back_min_y - 0.2, p[1]])
                rotate([-90, 0, 0])
                    cylinder(d = screw_d, h = D - back_min_y + 0.4);
            translate([p[0], D - head_depth, p[1]])
                rotate([-90, 0, 0])
                    cylinder(d = head_d, h = head_depth + 0.2);
        }
        // Shallow battery cradle on inner back wall
        xz_slab(bat_w, bat_h, 2, D - back_t - 0.6, D - back_t + 0.2,
                bat_cx, bat_cz);
    }
}

/* ---------- Printable knurled knob ---------- */
// After the nut counterbore: the 6.6 mm thread bore is approximately
// 4 mm high, followed by the 5.6 mm shaft bore for the remaining depth.
// The cube preserves a diametral rib only in the shaft section; its small
// overlap connects the rib to the knob body.
module shaft_bore_cutter(bore_d, thread_bore_d) {
    difference() {
        union() {
            translate([0, 0, ec11_nut_h])
                cylinder(d = thread_bore_d, h = ec11_thread_h);
            translate([0, 0, ec11_nut_h+ec11_thread_h])
                cylinder(d = bore_d,
                         h = shaft_bore_h-(ec11_nut_h+ec11_thread_h));
        }
        rotate([0, 0, shaft_bridge_angle])
            translate([-shaft_bridge_w/2, -bore_d/2-e,
                       ec11_nut_h+ec11_thread_h-0.2])
                cube([shaft_bridge_w, bore_d+2*e, shaft_bridge_h+0.2]);
    }
}

module knob() {
    bore_d = shaft_d + shaft_tol;
    thread_bore_d = ec11_thread_d + thread_tol;
    difference() {
        union() {
            cylinder(d = knob_d, h = knob_h - 0.6);
            translate([0, 0, knob_h - 0.6])
                cylinder(d1 = knob_d, d2 = knob_d - 1.2, h = 0.6);
        }
        // Axial knurling grooves
        for (i = [0 : knurl_count - 1])
            rotate([0, 0, i * 360 / knurl_count])
                translate([knob_d / 2, 0, -0.1])
                    cylinder(r = knurl_r, h = knob_h + 0.2, $fn = 12);
        // Thread and shaft bores after the nut counterbore.
        shaft_bore_cutter(bore_d, thread_bore_d);
        // Chamfered bore entry
        translate([0, 0, -0.05])
            cylinder(d1 = bore_d + 0.8, d2 = bore_d, h = 0.6);
        // Bottom counterbore for the EC11 encoder nut.
        translate([0, 0, -0.1])
            cylinder(d = ec11_nut_d + ec11_nut_clear,
                     h = ec11_nut_h + 0.1);
    }
}

/* ---------- Bed-oriented wrappers ---------- */
module front_flat() {
    translate([0, H, 0]) rotate([90, 0, 0]) front();
}

module back_flat() {
    translate([0, 0, D]) rotate([-90, 0, 0]) back();
}

/* ---------- Ghost electronics preview (assembly only) ---------- */
module device_ghost() {
    color("orange", 0.55)
        xz_slab(bat_w, bat_h, 2, D - back_t - bat_d, D - back_t, bat_cx, bat_cz);
    color("black", 0.7)
        xz_slab(win_w, win_h, win_r, front_t, front_t + 3, win_cx, win_cz);
    color("blue", 0.25)
        xz_slab(46, 31, 1.5, front_t + 3, front_t + 4.6, win_cx, win_cz);
    color("silver") {
        // EC11 body below shelf
        translate([enc_cx - 6, enc_cy - 6, shelf_z - 7])
            cube([12, 12, 7]);
        // M7 bushing
        translate([enc_cx, enc_cy, shelf_z])
            cylinder(d = 7, h = shelf_t + 1.5);
        // 5 mm shaft extending into knob
        translate([enc_cx, enc_cy, shelf_z + shelf_t])
            cylinder(d = shaft_d, h = knob_top_z - 1.5 - (shelf_z + shelf_t));
    }
}

echo(str("by_gemini.scad: ", W, " x ", D, " x ", H,
         " mm | knob top Z = ", knob_top_z,
         " mm | recess bottom Z = ", recess_bottom_z,
         " mm | shaft bore = ", shaft_d + shaft_tol, " mm"));

if (part == "front") {
    front_flat();
} else if (part == "back") {
    back_flat();
} else if (part == "knob") {
    knob();
} else if (part == "assembly") {
    back();
    %front();
    translate([enc_cx, enc_cy, knob_bottom_z]) color("dimgray") knob();
    if (show_device) device_ghost();
} else {
    front_flat();
    translate([W + 8, 0, 0]) back_flat();
    translate([2 * W + 16 + knob_d / 2, knob_d / 2, 0]) knob();
}
