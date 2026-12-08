// enclosure_lib.scad
// Simple parametric pedal enclosures (approx Hammond-style) in mm.
// Purpose: generate stable meshes for Blender render pipeline (not manufacturing-grade).

$fn = 64;

module rounded_box(size=[60,110,31], r=3) {
  // Minkowski rounded corners
  minkowski() {
    cube([size[0]-2*r, size[1]-2*r, size[2]-2*r], center=true);
    sphere(r=r);
  }
}

module enclosure_shell(
  w=60, d=110, h=31,
  wall=2.5,
  corner_r=3,
  lip=1.5
) {
  // outer
  difference() {
    rounded_box([w,d,h], r=corner_r);
    // inner cavity (open on bottom)
    translate([0,0,wall])
      rounded_box([w-2*wall, d-2*wall, h], r=max(0.5, corner_r-wall));
    // open bottom
    translate([0,0,-h]) cube([w*2,d*2,h*2], center=true);
  }

  // subtle top lip/rim to catch highlights
  translate([0,0,h/2 - lip/2])
    difference(){
      rounded_box([w-0.8,d-0.8,lip], r=max(0.5, corner_r-0.4));
      rounded_box([w-2.2,d-2.2,lip+0.2], r=max(0.5, corner_r-1.2));
    }
}

module enclosure_1590B()  { enclosure_shell(w=60,  d=112, h=31, wall=2.4, corner_r=3); }
module enclosure_125B()  { enclosure_shell(w=62,  d=122, h=34, wall=2.4, corner_r=3); }
module enclosure_1590BB() { enclosure_shell(w=94, d=119, h=34, wall=2.6, corner_r=3.5); }
module enclosure_1590A()  { enclosure_shell(w=50, d=92,  h=27, wall=2.2, corner_r=3); }

// selectable
size = "1590B"; // [1590B,125B,1590BB,1590A]

if (size=="1590B") enclosure_1590B();
if (size=="125B") enclosure_125B();
if (size=="1590BB") enclosure_1590BB();
if (size=="1590A") enclosure_1590A();
