# Đồ án tốt nghiệp: Mô phỏng thao tác 2 tay robot dual-arm 6-DOF (2 x UR5e) gấp vật liệu mềm

```text
Đỗ Văn Nghĩa - 22021516

1. Phần mềm cần có
   - MATLAB + Simulink + Simscape Multibody + khối MuJoCo Plant (Simulink-MuJoCo blockset).
   - Python 3.10 trở lên với các gói: torch, transformers, mujoco==3.13.0, numpy, scipy, opencv-python.
     (Bản mujoco 4.x không đọc được thuộc tính 'internal' của lưới vải trong cloth_cosim.xml.)
   - Lần chạy đầu cần có mạng: transformers tự tải SigLIP 'google/siglip-base-patch16-224' (khoảng 800 MB) về bộ nhớ đệm.

2. Chạy hệ thống
   - Mở MATLAB, chuyển vào thư mục DoAn\cosim_vuong_rl_phoihop, gõ:  giao_dien_vuong
   - Nếu lệnh 'python' của máy không phải bản Python có các gói trên, trước đó gõ:
       setenv('UR5E_PYTHON','<đường dẫn tới python.exe>')
   - Trên giao diện: chọn vị trí/góc xoay vải, màu vải, câu lệnh gấp (tiếng Anh), bấm GẤP VẢI.
     Giao diện tự khởi động máy chủ Python (camera_server.py), tạo cảnh (make_scene.py) và chạy mô hình UR5e_cosim_live.slx.
   - Kế hoạch mặc định: luật + PPO phối hợp hai tay. Muốn chỉ dùng kế hoạch theo luật: đặt biến môi trường UR5E_PLANNER=luat trước khi mở MATLAB.

3. Thư mục
   - DoAn\cosim_vuong_rl_phoihop : giao diện, mô hình Simulink, máy chủ Python, mesh UR5e (ur_assets, ur_stl).
       live\ và ra\ là thư mục làm việc tạm (tự ghi khi chạy).
   - DoAn\bifold          : mạng BiFold (SigLIP + LoRA + Transformer); ket_qua\bifold_sig.pt là trọng số đã huấn luyện
                             (lưu dạng float16 cho gọn, khi nạp tự chuyển về float32).
   - DoAn\dean_yumi       : động học, IK, phối hợp hai tay, mô hình MuJoCo hai tay UR5e.
   - DoAn\rl_phoihop      : môi trường và chính sách PPO (models\ppo_s0.npz); refs_a/refs_b.npy là dữ liệu huấn luyện lại.
   - DoAn\rl_gapvai       : lõi lập kế hoạch gấp, sinh lưới vải.
   - DoAn\cosim           : mẫu cảnh vải cloth_cosim.xml.
   - DoAn\ketqua_gui      : nhật ký và mô-men của mỗi lượt gấp (tự ghi khi chạy).

4. Huấn luyện lại (không bắt buộc)
   - BiFold: bifold\gen_data.py -> bifold\train_bifold_sig.py (hoặc notebook bifold\colab\bifold_sig_colab.ipynb).
   - PPO:    rl_phoihop\ppo_phoihop.py --iters 200 --seed 0 --out models\ppo_s0.npz   (dùng refs_a.npy, refs_b.npy có sẵn)
```
