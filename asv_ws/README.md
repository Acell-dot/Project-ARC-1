# ASV ARC Simulation (ROS 2 + Gazebo Sim)

Target: **ROS 2 Jazzy + Gazebo Harmonic** (nama plugin `gz-sim-*` seperti world kamu).

## Install & build
```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-robot-state-publisher \
                 ros-jazzy-tf2-ros-py python3-opencv python3-numpy
cd asv_ws && colcon build --symlink-install
source install/setup.bash
```

## Jalankan
```bash
ros2 launch asv_sim sim.launch.py lane:=a        # lintasan kiri
ros2 launch asv_sim sim.launch.py lane:=b        # lintasan kanan (cermin)
ros2 launch asv_sim sim.launch.py autonomous:=false   # robot diam, kendali manual lewat /cmd_vel
```
Robot spawn di dock, tunggu ~6 detik, lalu menjalankan satu putaran dan berhenti di dock.
Foto box tersimpan di `~/asv_captures/` (`*_annotated.jpg` dan `*_raw.jpg`).

## Isi RViz
Kamera + bounding box deteksi, foto hasil capture, deteksi bola/box (marker transparan di depan robot),
jalur centerline, titik lookahead, pusat gate, status state machine, model robot, TF.

## Topik penting
| Topik | Isi |
|---|---|
| `/camera/image_raw`, `/vision/image_annotated` | kamera mentah / dengan bounding box |
| `/vision/detections` | JSON deteksi (warna, jenis, x, y, range) |
| `/capture/trigger`, `/capture/image`, `/capture/info` | perintah foto, hasil foto, info file |
| `/nav/status` | state: FOLLOW / ALIGN / SHOOT / DONE |
| `/imu`, `/gps/fix`, `/mag`, `/odom_wheel`, `/odom_gt`, `/cmd_vel` | sensor & kendali |

## Mengubah lapangan
Edit `asv_sim/field.py` (posisi bola, box, jalur), lalu `python3 tools/make_world.py` dan build ulang.
Tes offline tanpa Gazebo: `python3 tools/sim_check.py a`.

## Batasan yang perlu kamu tahu
- Lokalisasi memakai pose ground-truth dari Gazebo (`/odom_gt`). Kamera dipakai untuk centering
  gate, menjaga bola di sisi yang benar, dan mendeteksi/memotret box. Di robot nyata ganti dengan GPS+IMU.
- Aturan sisi: lane A hijau di kanan arah jalan, merah di kiri. Lane B adalah cermin geometri lane A
  sehingga hijau di kiri (sesuai label peta: gate atas hijau di atas di kedua lane).
- Deteksi berbasis warna HSV; ubah `HSV_RANGES` di `vision_core.py` jika warna render berbeda.
