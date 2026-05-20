# MuJoCo MyCobot Inverse Kinematics

Workspace ini berisi simulasi robot myCobot di MuJoCo dan script Python untuk
menghitung inverse kinematics (IK) numerik pada end-effector robot.

Script utama adalah `inverse_kinematics.py`. Script ini membaca model MuJoCo,
mengambil posisi dan orientasi end-effector dari site `attachment_site`, lalu
mencari konfigurasi 6 joint arm utama supaya end-effector mencapai target yang
ditentukan.

## Isi Workspace

```text
.
├── inverse_kinematics.py
├── requirements.txt    # dependency Python
└── robot/
    ├── robot.xml          # model utama myCobot + gripper
    ├── reaching.xml       # scene reaching sederhana dengan site target
    ├── object_lift.xml    # scene pengambilan object
    ├── object_place.xml   # scene peletakan object
    └── meshes/            # file STL robot, gripper, object, dan placement
```

## Fitur Utama

- IK numerik berbasis damped least squares.
- Target posisi dalam meter.
- Target orientasi opsional dalam quaternion atau Euler XYZ derajat.
- Mode `--position-only` untuk mengabaikan orientasi.
- Random restart untuk membantu solver mencari solusi lebih baik.
- Viewer MuJoCo opsional untuk melihat hasil IK.
- Bisa mengambil target langsung dari site di XML, misalnya site `target` pada
  `robot/reaching.xml`, `robot/object_lift.xml`, atau `robot/object_place.xml`.

## Joint dan End-Effector

Solver memakai 6 joint arm berikut:

```text
link2_to_link1
link3_to_link2
link4_to_link3
link5_to_link4
link6_to_link5
link6output_to_link6
```

End-effector default:

```text
attachment_site
```

Site tersebut didefinisikan di `robot/robot.xml` pada bagian flange/gripper.

## Kebutuhan

- Python 3.10 atau lebih baru disarankan.
- Package Python di `requirements.txt`:
  - `numpy`
  - `mujoco`

Di environment yang sedang dipakai saat README ini dibuat, package `mujoco`
belum terpasang, jadi instal dependency terlebih dahulu sebelum menjalankan
solver.

## Setup

Dari root workspace:

```bash
cd /home/fauzan/Programming/Mujoco
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

Jika memakai environment sendiri, cukup jalankan `pip install -r requirements.txt`
di environment tersebut.

## Cara Menjalankan

Lihat semua opsi command:

```bash
python3 inverse_kinematics.py --help
```

Secara default script memakai model `robot/robot.xml`. Jika ingin memakai scene
lain, tambahkan argumen `--xml-file`.

### 1. IK ke posisi tertentu

Contoh mencari pose end-effector ke posisi `(x=0.20, y=0.00, z=0.20)` meter:

```bash
python3 inverse_kinematics.py --target-pos 0.20 0.00 0.20 --position-only
```

Output akan berisi status solver, sudut joint dalam radian dan derajat, posisi
akhir end-effector, target, serta error posisi.

### 2. IK ke site target dari scene reaching

Scene `robot/reaching.xml` memiliki site bernama `target`. Untuk menjadikan site
itu sebagai target:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/reaching.xml \
  --target-site-name target \
  --position-only
```

### 3. IK dengan target orientasi Euler

Gunakan `--target-rpy-deg` untuk memberi target orientasi dalam roll, pitch, yaw
format Euler XYZ derajat:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/robot.xml \
  --target-pos 0.20 0.00 0.20 \
  --target-rpy-deg 0 90 0
```

### 4. IK dengan target quaternion

Quaternion memakai format `w x y z`:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/robot.xml \
  --target-pos 0.20 0.00 0.20 \
  --target-quat 1 0 0 0
```

Jangan memakai `--target-quat` dan `--target-rpy-deg` bersamaan.

### 5. Menentukan seed awal joint

Seed awal bisa diberikan dalam derajat:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/robot.xml \
  --target-pos 0.20 0.00 0.20 \
  --position-only \
  --initial-joints-deg 0 20 -40 0 30 0
```

Atau dalam radian:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/robot.xml \
  --target-pos 0.20 0.00 0.20 \
  --position-only \
  --initial-joints-rad 0 0.35 -0.70 0 0.52 0
```

### 6. Menampilkan hasil di MuJoCo Viewer

Tambahkan `--render` untuk membuka viewer:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/reaching.xml \
  --target-site-name target \
  --position-only \
  --render
```

Secara default viewer akan terbuka sampai jendela ditutup. Jika ingin viewer
otomatis berhenti setelah beberapa detik:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/reaching.xml \
  --target-site-name target \
  --position-only \
  --render \
  --render-seconds 5
```

Durasi animasi dari seed awal ke solusi dapat diatur dengan:

```bash
--animate-seconds 2
```

## Parameter Solver yang Sering Diubah

- `--max-iters`: jumlah iterasi maksimum per attempt.
- `--position-tol-mm`: toleransi error posisi dalam milimeter.
- `--rotation-tol-deg`: toleransi error orientasi dalam derajat.
- `--damping`: damping untuk damped least squares.
- `--step-size`: skala update joint setiap iterasi.
- `--max-delta-deg`: batas perubahan joint per iterasi.
- `--rotation-weight`: bobot error rotasi dibanding error posisi.
- `--random-restarts`: jumlah seed acak tambahan.
- `--seed`: seed random agar hasil restart reproducible.

Contoh tuning:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/reaching.xml \
  --target-site-name target \
  --position-only \
  --max-iters 500 \
  --position-tol-mm 0.5 \
  --random-restarts 12
```

## Membaca Output

Output utama:

- `Status`: `SUCCESS` jika memenuhi toleransi, `BEST_EFFORT` jika hanya solusi
  terbaik yang ditemukan.
- `Joint rad`: hasil sudut joint dalam radian.
- `Joint deg`: hasil sudut joint dalam derajat.
- `EE pos final`: posisi akhir end-effector.
- `Target pos`: posisi target.
- `Pos error`: selisih posisi end-effector terhadap target.
- `Rot error`: selisih orientasi jika target orientasi dipakai.

Jika status `BEST_EFFORT`, script keluar dengan exit code `1`. Coba target yang
lebih reachable, naikkan `--random-restarts`, naikkan `--max-iters`, atau pakai
`--position-only` jika orientasi tidak wajib.

## Scene XML

`robot/robot.xml` adalah model dasar myCobot dan gripper. File scene lain
meng-include model ini:

- `robot/reaching.xml`: target sederhana untuk uji reaching.
- `robot/object_lift.xml`: target dan object box untuk skenario lifting.
- `robot/object_place.xml`: object box dan area placement cube.

Untuk memakai target dari scene, gunakan:

```bash
--xml-file robot/nama_scene.xml --target-site-name target
```

Contoh:

```bash
python3 inverse_kinematics.py \
  --xml-file robot/object_place.xml \
  --target-site-name target \
  --position-only
```

## Troubleshooting

### `ModuleNotFoundError: No module named 'mujoco'`

Install package MuJoCo:

```bash
pip install -r requirements.txt
```

### XML default tidak ditemukan

Gunakan `--xml-file robot/robot.xml` atau scene XML lain di folder `robot/`.

### Viewer tidak muncul

Pastikan menjalankan dari environment desktop yang punya akses display. Untuk
server/headless, jalankan tanpa `--render`.

### Solver tidak mencapai target

Kemungkinan target berada di luar workspace robot atau orientasinya sulit
dicapai. Coba:

```bash
--position-only --random-restarts 12 --max-iters 500
```

atau ubah target posisi agar lebih dekat dengan jangkauan robot.
