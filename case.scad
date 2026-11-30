// Case for XIAO ESP32-C5 + 2.4" TFT + rotary encoder + SMA on 50x70 perfboard
// All values in mm, estimated from photos: VERIFY WITH CALIPERS before printing.
// Origin: X=0 left edge of display PCB, Y=0 bottom (ruler-side) edge of perfboard,
//         Z=0 inner floor of the case.

part = "both";        // "base", "lid", "both" (print layout), "assembly"
show_device = false;  // ghost of the electronics (assembly preview only)

/* [Battery / stack] */
battery_h    = 5;     // reserved for the battery
solder_clear = 2;     // solder joints and wires under the perfboard
pcb_t        = 1.6;

// heights above the TOP face of the perfboard
disp_pcb_z   = 4.0;   // underside of display PCB
disp_glass_z = 9.0;   // front face of display glass
sma_z        = 1.8;   // SMA axis
enc_z        = 6.0;   // encoder shaft axis
usb_z        = 7.7;   // USB-C centre
inner_above  = 12.0;  // perfboard top -> inside of lid
split_above  = 9.5;   // perfboard top -> base/lid parting line

/* [Positions in X/Y] */
perf_x = [26, 96];    perf_y = [0, 50];
perf_holes = [[28,2], [28,48], [94,2], [94,48]];
disp_x = [0, 70.5];   disp_y = [1.8, 48.5];
disp_holes = [[2.5,6.5], [2.5,44.5]];   // left-hand display holes
win_c = [38, 25];     win_size = [50, 38];
sma_x = 16;
usb_x = 81.8;
enc_y = 14;
enc_face_x = 99;      // front face of encoder metal body
buttons = [[77.6,28], [86.2,28]];       // XIAO R / B

/* [Openings] */
sma_d = 6.6;          // 1/4"-36 SMA thread
enc_d = 7.4;          // M7 encoder bushing
usb_w = 12.5;  usb_h = 7;   // room for the plug overmould
button_holes = false;
button_d = 2;

/* [Case] */
wall = 2.4;  floor_t = 2;  lid_t = 2;  corner_r = 3;
lip_t = 1.2; lip_h = 3;    gap = 0.15;
snap = 0.35;          // snap bump protrusion beyond lip
pins = true;          // locating pins in PCB mounting holes
perf_pin_d = 1.6;  disp_pin_d = 2.0;  pin_h = 1.4;

/* [Hidden] */
$fn = 48;
e = 0.02;
PB = battery_h + solder_clear;   // perfboard underside
PT = PB + pcb_t;                 // perfboard top
Zs = PT + split_above;
Zi = PT + inner_above;
xmin = -0.6;  xmax = enc_face_x + 0.2;
ymin = -0.6;  ymax = 51.2;
snaps_front = [30, 60];          // x positions on the Y-min wall
snaps_back  = [40, 62];          // x positions on the Y-max wall

// rounded box: inner footprint grown by g
module rbox(g, z0, z1, r) {
    hull() for (x = [xmin-g+r, xmax+g-r], y = [ymin-g+r, ymax+g-r])
        translate([x, y, z0]) cylinder(r = r, h = z1 - z0);
}

// cylinders along the wall normal
module ycyl(x, z, d) { translate([x, ymax-2, z]) rotate([-90,0,0]) cylinder(d=d, h=wall+4); }
module xcyl(y, z, d) { translate([xmax-2, y, z]) rotate([0,90,0])  cylinder(d=d, h=wall+4); }

module connector_holes() {
    ycyl(sma_x, PT+sma_z, sma_d);
    xcyl(enc_y, PT+enc_z, enc_d);
    // USB-C, rounded slot
    translate([usb_x, ymax-2, PT+usb_z]) rotate([-90,0,0])
        hull() for (s = [-1,1], t = [-1,1])
            translate([s*(usb_w/2-1.5), t*(usb_h/2-1.5), 0]) cylinder(r=1.5, h=wall+4);
}

// slots so the board can be lowered in with SMA and encoder already mounted
module sma_slot(w, z1) {
    translate([sma_x-w/2, ymax-e, PT+sma_z]) cube([w, wall+2*e, z1-(PT+sma_z)]);
}
module enc_slot(w, z1) {
    translate([xmax-e, enc_y-w/2, PT+enc_z]) cube([wall+2*e, w, z1-(PT+enc_z)]);
}

module snap_bars(r, len) {
    off = lip_t - gap - (0.5 - snap);   // bar axis relative to cavity face
    z = Zs - lip_h/2;
    for (x = snaps_front) translate([x-len/2, ymin-off, z]) rotate([0,90,0]) cylinder(r=r, h=len);
    for (x = snaps_back)  translate([x-len/2, ymax+off, z]) rotate([0,90,0]) cylinder(r=r, h=len);
}

module base() {
    difference() {
        rbox(wall, -floor_t, Zs, corner_r);
        rbox(0, 0, Zs+1, 1);                   // cavity
        rbox(lip_t, Zs-lip_h-gap, Zs+1, 1.6);  // rebate for lid lip
        snap_bars(0.55, 9);                    // snap grooves
        connector_holes();
        sma_slot(sma_d, Zs+1);
        enc_slot(enc_d, Zs+1);
    }
    // perfboard standoffs
    for (p = perf_holes) translate([p.x, p.y, -e]) {
        cylinder(d=4.5, h=PB+e);
        if (pins) cylinder(d=perf_pin_d, h=PB+pin_h);
    }
    // display PCB supports (left end overhangs the perfboard)
    for (p = disp_holes) {
        h = PT + disp_pcb_z;
        translate([0,0,-e]) hull() {
            translate([p.x, p.y, 0]) cylinder(d=4.5, h=h+e);
            translate([xmin-e, p.y-1.5, 0]) cube([1, 3, h+e]);
        }
        if (pins) translate([p.x, p.y, 0]) cylinder(d=disp_pin_d, h=h+pin_h);
    }
}

module lid() {
    difference() {
        union() {
            // top shell
            difference() {
                rbox(wall, Zs, Zi+lid_t, corner_r);
                rbox(0, Zs-1, Zi, 1);
            }
            // lip + snap bumps
            difference() {
                rbox(lip_t-gap, Zs-lip_h, Zs+e, 1.5);
                rbox(0, Zs-lip_h-1, Zs+1, 1);
            }
            snap_bars(0.5, 8);
            // tongues that close the assembly slots
            sma_slot(sma_d-2*gap, Zs+e);
            enc_slot(enc_d-2*gap, Zs+e);
            // display bezel
            translate([win_c.x-win_size.x/2-2, win_c.y-win_size.y/2-1.7, PT+disp_glass_z+0.4])
                cube([win_size.x+4, win_size.y+3.4, Zi-(PT+disp_glass_z+0.4)+e]);
            // hold-downs: perfboard right corners
            for (p = [perf_holes[2], perf_holes[3]])
                translate([p.x, p.y, PT+0.15]) cylinder(d=3.5, h=Zi-PT-0.15+e);
            // hold-downs: display left corners
            for (p = disp_holes) {
                z = PT + disp_pcb_z + pcb_t + 0.15;
                translate([p.x, p.y, z]) cylinder(d=3.6, h=Zi-z+e);
            }
        }
        connector_holes();
        // display window with chamfer
        translate([win_c.x, win_c.y, 0]) {
            translate([-win_size.x/2, -win_size.y/2, PT])
                cube([win_size.x, win_size.y, Zi+lid_t]);
            hull() {
                translate([-win_size.x/2, -win_size.y/2, Zi+lid_t-1.2])
                    cube([win_size.x, win_size.y, e]);
                translate([-win_size.x/2-1.2, -win_size.y/2-1.2, Zi+lid_t])
                    cube([win_size.x+2.4, win_size.y+2.4, e]);
            }
        }
        if (button_holes) for (b = buttons)
            translate([b.x, b.y, Zi-1]) cylinder(d=button_d, h=lid_t+2);
    }
}

module device() {
    color("blue") translate([perf_x[0], perf_y[0], PB])
        cube([perf_x[1]-perf_x[0], perf_y[1]-perf_y[0], pcb_t]);
    color("darkblue") translate([disp_x[0], disp_y[0], PT+disp_pcb_z])
        cube([disp_x[1]-disp_x[0], disp_y[1]-disp_y[0], pcb_t]);
    color("black") translate([4.5, 3.3, PT+disp_pcb_z+pcb_t])
        cube([61.5, 44, disp_glass_z-disp_pcb_z-pcb_t]);
    color("silver") {
        translate([usb_x-8.9, 29.5, PT+4.9]) cube([17.8, 20, 1.2]);              // XIAO
        translate([usb_x-4.5, 43.3, PT+usb_z-1.6]) cube([9, 7.3, 3.2]);          // USB-C
        translate([89, 7.8, PT+0.3]) cube([enc_face_x-89, 12.4, 11]);            // encoder
        translate([enc_face_x, enc_y, PT+enc_z]) rotate([0,90,0]) cylinder(d=7, h=7);
        translate([enc_face_x+7, enc_y, PT+enc_z]) rotate([0,90,0]) cylinder(d=6, h=7);
    }
    color("gold") translate([sma_x, 48.5, PT+sma_z]) rotate([-90,0,0]) {
        cylinder(d=8.8, h=2.2, $fn=6);
        cylinder(d=6.3, h=13.5);
    }
    color("orange", 0.6) translate([34, 8, 0]) cube([50, 34, battery_h]);        // 503450 cell
}

if (part == "base") translate([0,0,floor_t]) base();
else if (part == "lid") translate([0, ymax, Zi+lid_t]) rotate([180,0,0]) lid();
else if (part == "assembly") {
    base();
    %lid();
    if (show_device) device();
} else {
    translate([0,0,floor_t]) base();
    // lid flipped onto its flat face, next to the base
    translate([0, 2*ymax + wall + 10, Zi+lid_t]) rotate([180,0,0]) lid();
}