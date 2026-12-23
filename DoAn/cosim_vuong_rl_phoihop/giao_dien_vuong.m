%%
function giao_dien_vuong()
% GIAO_DIEN_VUONG  Bảng điều khiển (uifigure) - gấp vải đôi UR5e: Simulink + MuJoCo + camera + BiFold.
%   - Nhập vị trí vải (thanh trượt / gõ số / mẫu có sẵn) + câu lệnh BiFold, bấm "GẤP VẢI".
%   - Hiện rõ mạng đang dùng (BiFold gốc SigLIP hay U-Net), ảnh camera có 4 điểm kẹp/thả + heatmap, kết quả, mô-men.
%   - Lần đầu tạo UR5e_cosim_live.slx; các lần sau chỉ thay kế hoạch + vị trí vải.
%   - Trong lúc Simulink đang chạy MATLAB bận nên ảnh trong bảng này chỉ cập nhật sau khi chạy xong;
%     video trực tiếp xem ở cửa sổ của máy chủ camera.
%   Cần MATLAB >= R2018b (uigridlayout); bản cũ hơn tự động dùng giao_dien_vuong_co_dien.m.
if isempty(which('uigridlayout')), giao_dien_vuong_co_dien(); return; end
PYTHON = 'python';                                    % lenh/duong dan python co torch, mujoco, scipy, opencv
pythonOverride = getenv('UR5E_PYTHON');
if ~isempty(pythonOverride)
    PYTHON = pythonOverride;
elseif ispc
    pythonLocal = fullfile(getenv('USERPROFILE'),'AppData','Local','Python','pythoncore-3.14-64','python.exe');
    if isfile(pythonLocal), PYTHON = pythonLocal; end
end
root = fileparts(mfilename('fullpath')); DOAN = fileparts(root); live = fullfile(root,'live');
if ~exist(live,'dir'), mkdir(live); end                % thu muc trao doi voi may chu (tao lai neu giai nen bo mat thu muc rong)

% ---- bang mau
BG = [0.94 0.95 0.97]; CARD = [1 1 1]; NAVY = [0.07 0.14 0.29]; GREEN = [0.10 0.58 0.30]; ORANGE = [0.90 0.45 0.05];
GREY = [0.46 0.49 0.54]; RED = [0.82 0.16 0.16]; TXT = [0.10 0.12 0.18]; BLUE = [0.15 0.39 0.78]; LINE = [0.85 0.87 0.90];
lim = struct('dx',[-0.05 0.05],'dy',[-0.10 0.10],'yaw',[-10 10]); def = struct('dx',0.03,'dy',0,'yaw',-4);
logLines = {}; lastViewTime = 0; busy = false; stopRequested = false; sceneProcess = []; tmr = [];

fig = uifigure('Name','Gấp vải đôi UR5e - camera + BiFold','Position',[60 40 1240 800],'Color',BG,'CloseRequestFcn',@onClose);
G = uigridlayout(fig,[2 1]); G.RowHeight = {64,'1x'}; G.ColumnWidth = {'1x'}; G.Padding = [0 0 0 0]; G.RowSpacing = 0; G.BackgroundColor = BG;

% ================= tiêu đề =================
H = uipanel(G,'BackgroundColor',NAVY,'BorderType','none');
HG = uigridlayout(H,[1 2]); HG.ColumnWidth = {'1x',430}; HG.Padding = [20 10 16 10]; HG.ColumnSpacing = 10; HG.BackgroundColor = NAVY;
uilabel(HG,'Text','MÔ PHỎNG ROBOT 2 TAY 6 DOF GẤP VẢI','FontSize',21,'FontWeight','bold','FontColor','w');
badge = uilabel(HG,'Text','Máy chủ camera: chưa chạy','FontSize',14,'FontWeight','bold','FontColor','w','BackgroundColor',GREY,'HorizontalAlignment','center');

% ================= thân =================
B = uigridlayout(G,[1 2]); B.ColumnWidth = {410,'1x'}; B.Padding = [14 14 14 14]; B.ColumnSpacing = 14; B.BackgroundColor = BG;

% ---------- cột trái ----------
L = uigridlayout(B,[4 1]); L.RowHeight = {282,104,138,'1x'}; L.Padding = [0 0 0 0]; L.RowSpacing = 12; L.BackgroundColor = BG;

% 1. vị trí vải
c1 = uipanel(L,'Title','  1. Vị trí tâm vải trên bàn','BackgroundColor',CARD,'FontWeight','bold','FontSize',14,'ForegroundColor',BLUE);
g1 = uigridlayout(c1,[5 3]); g1.RowHeight = {48,48,48,32,32}; g1.ColumnWidth = {70,'1x',84}; g1.Padding = [14 8 14 8]; g1.RowSpacing = 5; g1.BackgroundColor = CARD;
key = {'dx','dy','yaw'}; nm = {'dx (m)','dy (m)','yaw (độ)'}; sl = cell(1,3); ed = cell(1,3);
tips = {'Lệch tâm vải theo trục x của bàn (m)','Lệch tâm vải theo trục y của bàn (m)','Góc xoay vải quanh trục thẳng đứng (độ)'};
for k = 1:3
    r = lim.(key{k}); v = def.(key{k});
    uilabel(g1,'Text',nm{k},'FontSize',13,'FontColor',TXT);
    sl{k} = uislider(g1,'Limits',r,'Value',v,'MajorTicks',[r(1) 0 r(2)],'MinorTicks',[],'Tooltip',tips{k},'ValueChangedFcn',@(s,~) slMoved(k));
    ed{k} = uieditfield(g1,'numeric','Value',v,'FontSize',13,'HorizontalAlignment','center','ValueDisplayFormat','%.3g','Tooltip',[tips{k} ' - gõ số rồi Enter'],'ValueChangedFcn',@(s,~) edTyped(k));
end
uilabel(g1,'Text','Vị trí:','FontSize',13,'FontColor',TXT);
ddPre = uidropdown(g1,'Items',{'Mặc định (0.03, 0, -4)','Lệch nhẹ (0.03, 0.05, 7)','Xa (0.05, 0.10, 10)','Ngẫu nhiên trong vùng'},'ItemsData',1:4,'Value',1,'FontSize',12,'Tooltip','Chọn nhanh một vị trí vải','ValueChangedFcn',@preset);
ddPre.Layout.Column = [2 3];
uilabel(g1,'Text','Màu vải:','FontSize',13,'FontColor',TXT);
colNames = {'Đỏ (mặc định)','Trắng','Đen','Xanh lá','Xanh dương','Vàng','Xám','Ngẫu nhiên'};
colRGB = [0.85 0.2 0.2; 1 1 1; 0.03 0.03 0.03; 0.1 0.8 0.2; 0.1 0.2 0.9; 1 0.9 0.1; 0.5 0.5 0.5; 0 0 0];
ddCol = uidropdown(g1,'Items',colNames,'ItemsData',1:8,'Value',1,'FontSize',12,'Tooltip','Màu vải gửi cho camera mô phỏng');
ddCol.Layout.Column = [2 3];

% 2. câu lệnh
c2 = uipanel(L,'Title','  2. Câu lệnh cho BiFold (tiếng Anh)','BackgroundColor',CARD,'FontWeight','bold','FontSize',14,'ForegroundColor',BLUE);
g2 = uigridlayout(c2,[2 1]); g2.RowHeight = {32,32}; g2.Padding = [14 8 14 8]; g2.RowSpacing = 5; g2.BackgroundColor = CARD;
kvec_ = [0 2 1 3]; kmap_ = @(i) kvec_(i);   % o dropdown 1..4 -> k: 0 tren-xuong, 2 duoi-len, 1 trai-phai, 3 phai-trai
phr = {'fold the cloth in half from the top edge to the bottom edge', ...
       'fold the cloth in half from the bottom edge to the top edge', ...
       'fold the cloth in half from the left edge to the right edge', ...
       'fold the cloth in half from the right edge to the left edge'};
ddCmd = uidropdown(g2,'Items',{'Hướng 1: từ cạnh trên xuống cạnh dưới (gần → xa)','Hướng 2: từ cạnh dưới lên (xa → gần)','Hướng 3: từ trái sang phải','Hướng 4: từ phải sang trái'},'ItemsData',1:4,'Value',1,'FontSize',12,'Tooltip','Chọn hướng gấp: câu lệnh bên dưới tự điền theo','ValueChangedFcn',@cmdPick);
edCmd = uieditfield(g2,'text','Value',phr{1},'FontSize',12,'Tooltip','Có thể sửa tự do để thử câu lệnh mới');

% 3. điều khiển
c3 = uipanel(L,'Title','  3. Điều khiển','BackgroundColor',CARD,'FontWeight','bold','FontSize',14,'ForegroundColor',BLUE);
g3 = uigridlayout(c3,[2 3]); g3.RowHeight = {'1x',34}; g3.ColumnWidth = {'1x','1x','1x'}; g3.Padding = [14 10 14 10]; g3.RowSpacing = 8; g3.ColumnSpacing = 8; g3.BackgroundColor = CARD;
btnGo = uibutton(g3,'push','Text','▶  GẤP VẢI','FontSize',20,'FontWeight','bold','FontColor','w','BackgroundColor',GREEN,'Tooltip','Bắt đầu một lượt gấp với vị trí và câu lệnh ở trên','ButtonPushedFcn',@go);
btnGo.Layout.Row = 1; btnGo.Layout.Column = [1 2];
btnStop = uibutton(g3,'push','Text','■  DỪNG','FontSize',14,'FontWeight','bold', ...
    'FontColor','w','BackgroundColor',RED,'Enable','off','Tooltip','Dừng mô phỏng đang chạy','ButtonPushedFcn',@requestStop);
btnStop.Layout.Row = 1; btnStop.Layout.Column = 3;
btnRef = uibutton(g3,'push','Text','Làm mới ảnh','FontSize',12,'Tooltip','Tải lại ảnh camera mới nhất','ButtonPushedFcn',@(~,~) refresh(true)); btnRef.Layout.Row = 2; btnRef.Layout.Column = 1;
btnTor = uibutton(g3,'push','Text','Xem mô-men','FontSize',12,'Tooltip','Mở đồ thị mô-men 12 khớp của lượt gấp gần nhất','ButtonPushedFcn',@showTorque); btnTor.Layout.Row = 2; btnTor.Layout.Column = 2;
btnDir = uibutton(g3,'push','Text','Mở thư mục','FontSize',12,'Tooltip','Mở thư mục chứa chương trình và kết quả','ButtonPushedFcn',@(~,~) openFolder()); btnDir.Layout.Row = 2; btnDir.Layout.Column = 3;

% 4. mạng đang dùng
c4 = uipanel(L,'Title','  4. Mạng nhận diện đang dùng','BackgroundColor',CARD,'FontWeight','bold','FontSize',14,'ForegroundColor',BLUE);
g4 = uigridlayout(c4,[1 1]); g4.Padding = [10 6 10 6]; g4.BackgroundColor = CARD;
mdl = uitextarea(g4,'Value',{'(máy chủ camera chưa chạy)'},'Editable','off','FontSize',12,'BackgroundColor',CARD,'FontColor',GREY);

% ---------- cột phải ----------
Rg = uigridlayout(B,[3 1]); Rg.RowHeight = {'1x',96,160}; Rg.Padding = [0 0 0 0]; Rg.RowSpacing = 12; Rg.BackgroundColor = BG;

c5 = uipanel(Rg,'Title','  Camera + BiFold (ảnh mới nhất)','BackgroundColor',CARD,'FontWeight','bold','FontSize',14,'ForegroundColor',BLUE);
g5 = uigridlayout(c5,[1 1]); g5.Padding = [4 4 4 4]; g5.BackgroundColor = CARD;
ax = uiaxes(g5); ax.Visible = 'off'; ax.XTick = []; ax.YTick = []; ax.Color = CARD;
text(ax,0.5,0.5,sprintf('Chưa có ảnh.\nBấm GẤP VẢI (hoặc "Làm mới ảnh" khi máy chủ camera đang chạy).'),'HorizontalAlignment','center','Color',GREY,'FontSize',14);
ax.XLim = [0 1]; ax.YLim = [0 1];

% thẻ kết quả
KP = uigridlayout(Rg,[1 4]); KP.ColumnWidth = {'1x','1x','1x','1x'}; KP.Padding = [0 0 0 0]; KP.ColumnSpacing = 12; KP.BackgroundColor = BG;
kRes = kpi(KP,'KẾT QUẢ');  kL = kpi(KP,'GÓC TRÁI (mm)');  kR = kpi(KP,'GÓC PHẢI (mm)');  kT = kpi(KP,'MÔ-MEN CẤP ĐỈNH (N·m)');

c7 = uipanel(Rg,'Title','  Nhật ký','BackgroundColor',CARD,'FontWeight','bold','FontSize',14,'ForegroundColor',BLUE);
g7 = uigridlayout(c7,[1 1]); g7.Padding = [6 4 6 6]; g7.BackgroundColor = CARD;
lst = uitextarea(g7,'Value',{'Sẵn sàng.'},'Editable','off','FontName','Consolas','FontSize',11);

addlog('Sẵn sàng. Nhập vị trí vải rồi bấm GẤP VẢI.');
tmr = timer('ExecutionMode','fixedSpacing','Period',1.5,'BusyMode','drop','TimerFcn',@(~,~) refresh(false));
start(tmr); refresh(true);

    % ================= hàm phụ =================
    function lab = kpi(parent,title)
        p = uipanel(parent,'BackgroundColor',CARD,'BorderType','line');
        gg = uigridlayout(p,[2 1]); gg.RowHeight = {22,'1x'}; gg.Padding = [8 8 8 6]; gg.RowSpacing = 0; gg.BackgroundColor = CARD;
        uilabel(gg,'Text',title,'FontSize',11,'FontColor',GREY,'FontWeight','bold','HorizontalAlignment','center');
        lab = uilabel(gg,'Text','-','FontSize',28,'FontWeight','bold','FontColor',GREY,'HorizontalAlignment','center');
    end
    function addlog(s)
        logLines{end+1} = sprintf('%s  %s',datestr(now,'HH:MM:SS'),s);
        if numel(logLines) > 200, logLines(1:end-200) = []; end
        if isvalid(lst)
            lst.Value = logLines; try, scroll(lst,'bottom'); catch, end
            drawnow limitrate;
        end
    end
    function cmdPick(s,~)
        edCmd.Value = phr{s.Value};
    end
    function slMoved(k)
        v = sl{k}.Value; if k == 3, v = round(v*10)/10; else, v = round(v*1000)/1000; end
        ed{k}.Value = v;
    end
    function edTyped(k)
        v = ed{k}.Value; r = lim.(key{k});
        vc = min(max(v,r(1)),r(2));
        if vc ~= v
            ed{k}.Value = vc;
            addlog(sprintf('%s nằm ngoài vùng cho phép, đã đưa về %g (vùng %g đến %g).',key{k},vc,r(1),r(2)));
        end
        sl{k}.Value = vc;
    end
    function preset(s,~)
        switch s.Value
            case 1, v = [0.03 0 -4];
            case 2, v = [0.03 0.05 7];
            case 3, v = [0.05 0.10 10];
            otherwise, v = [lim.dx(1)+rand*diff(lim.dx), lim.dy(1)+rand*diff(lim.dy), lim.yaw(1)+rand*diff(lim.yaw)]; v = [round(v(1),3) round(v(2),3) round(v(3),1)];
        end
        for kk = 1:3, sl{kk}.Value = v(kk); ed{kk}.Value = v(kk); end
    end
    function alive = serverAlive()
        d = dir(fullfile(live,'alive.txt')); alive = ~isempty(d) && (now - d(1).datenum)*86400 < 8;
    end
    function refresh(force)
        if ~isvalid(fig), return; end
        try
            mf = fullfile(live,'model.txt'); al = serverAlive();
            if exist(mf,'file') == 2 && al
                parts = strsplit(strtrim(fileread(mf)),'|'); while numel(parts) < 4, parts{end+1} = ''; end
                if strcmp(parts{1},'SIG')
                    badge.Text = 'ĐANG DÙNG: BiFold gốc (SigLIP + LoRA)'; badge.BackgroundColor = GREEN;
                    mdl.Value = {'BiFold gốc (arXiv 2501.16458, bản của đồ án)','Mạng: SigLIP + LoRA + Transformer 8 khối',['Tệp: ' parts{3}],'Đọc ảnh + CÂU LỆNH -> 4 điểm kẹp/thả'}; mdl.FontColor = GREEN;
                else
                    badge.Text = 'CẢNH BÁO: đang dùng U-Net nhỏ (không phải BiFold gốc)'; badge.BackgroundColor = ORANGE;
                    mdl.Value = {'U-Net nhỏ (không có câu lệnh)',['Tệp: ' parts{3}],'Muốn dùng BiFold gốc: đặt bifold_sig.pt vào bifold\ket_qua','rồi khởi động lại máy chủ camera'}; mdl.FontColor = ORANGE;
                end
            else
                badge.Text = 'Máy chủ camera: chưa chạy (tự khởi động khi bấm GẤP VẢI)'; badge.BackgroundColor = GREY;
            end
            vf = fullfile(live,'view.png'); d = dir(vf);
            if ~isempty(d) && (force || (d(1).datenum > lastViewTime && ~busy))
                im = imread(vf); lastViewTime = d(1).datenum;
                cla(ax); image(ax,im); ax.YDir = 'reverse'; axis(ax,'image'); ax.Visible = 'off';
            elseif isempty(d) && force
                addlog('Chưa có ảnh camera: hãy bấm GẤP VẢI trước.');
            end
        catch
        end
    end
    function showResults()
        try
            R = evalin('base','R_cosim');
            if R.ok, kRes.Text = 'ĐẠT'; kRes.FontColor = GREEN; else, kRes.Text = 'KHÔNG ĐẠT'; kRes.FontColor = RED; end
            kL.Text = sprintf('%.1f',R.err_l_mm); kR.Text = sprintf('%.1f',R.err_r_mm);
            kL.FontColor = TXT; kR.FontColor = TXT;
            if ~R.finite
                addlog('Không đánh giá được sai số sau gấp vì tọa độ vải không hợp lệ.');
            elseif ~R.ok
                addlog(sprintf('Gấp không đạt. Góc trái lệch %.2f mm, góc phải lệch %.2f mm so với đích. Yêu cầu cả hai dưới %g mm.',R.err_l_mm,R.err_r_mm,R.limit_mm));
            end
        catch
            kRes.Text = '?'; kRes.FontColor = GREY;
        end
        try
            pk = R.newton.applied_peak_Nm;
            kT.Text = sprintf('%.1f',pk); kT.FontColor = TXT;
            addlog(sprintf('Mô-men cấp đỉnh %.1f N·m tại %s.',pk,R.newton.applied_peak_joint));
        catch
            kT.Text = '-';
        end
    end
    function showTorque(~,~)
        pf = fullfile(root,'cosim_torque.png');
        if exist(pf,'file') ~= 2
            addlog('Chưa có cosim_torque.png: hãy chạy một lượt gấp trước.');
            try, uialert(fig,'Chưa có đồ thị mô-men. Hãy chạy một lượt gấp trước.','Chưa có dữ liệu','Icon','info'); catch, end
            return;
        end
        figure('Name','Mô-men 12 khớp','NumberTitle','off','Color','w','Position',[60 60 1300 880]); imshow(imread(pf));
    end
    function openFolder()
        try
            if ispc, winopen(root); elseif ismac, system(['open "' root '"']); else, system(['xdg-open "' root '" &']); end
        catch, addlog(['Thư mục: ' root]); end
    end
    function onClose(~,~)
        if busy, requestStop(); return; end
        try, stop(tmr); delete(tmr); catch, end
        delete(fig);
    end

    % ================= thời gian từng bước =================
    function showTimeline()
        f = fullfile(live,'timing.csv');
        if exist(f,'file') ~= 2, return; end
        try
            L = strsplit(strtrim(fileread(f)), sprintf('\n'));
            T = []; S = []; lab = {};
            for i = 1:numel(L)
                p = regexp(strtrim(L{i}), '^([^,]*),([^,]*),(.*)$', 'tokens', 'once');
                if isempty(p), continue; end
                T(end+1) = str2double(p{1}); S(end+1) = str2double(p{2}); lab{end+1} = strtrim(p{3}); %#ok<AGROW>
            end
            [T, ix] = sort(T); S = S(ix); lab = lab(ix);
            out = {'--- THOI GIAN TUNG BUOC (giay tu luc bam GAP VAI | +giay so voi moc truoc) ---'};
            lastT = NaN; lastS = NaN;
            for i = 1:numel(T)
                dt = 0; if i > 1, dt = T(i) - T(i-1); end
                extra = '';
                if strncmp(lab{i}, 'Mo phong t=', 11) && ~isnan(S(i))
                    if ~isnan(lastS) && S(i) > lastS
                        extra = sprintf('  => %.1f s thuc cho 1 s mo phong', (T(i)-lastT)/(S(i)-lastS));
                    end
                    lastT = T(i); lastS = S(i);
                end
                out{end+1} = sprintf('%7.1f  (+%6.1f)  %s%s', T(i)-T(1), dt, lab{i}, extra); %#ok<AGROW>
            end
            fid = fopen(fullfile(root,'thoi_gian_cac_buoc.txt'),'w');
            if fid > 0, fprintf(fid,'%s\n',out{:}); fclose(fid); end
            fprintf('%s\n',out{:});
            for i = 1:numel(out), addlog(out{i}); end
        catch ME
            addlog(['Khong in duoc thoi gian tung buoc: ' ME.message]);
        end
    end

    function writeRunToken(value)
        fid = fopen(fullfile(live,'gui_run_token.txt'),'w');
        if fid < 0, error('Khong ghi duoc trang thai phien mo phong.'); end
        fprintf(fid,'%s',value);
        fclose(fid);
    end

    function requestStop(~,~)
        if ~busy || stopRequested, return; end
        stopRequested = true;
        btnStop.Enable = 'off';
        btnGo.Text = 'ĐANG DỪNG ...';
        try, writeRunToken('STOP'); catch ME, disp(ME.message); end
        if ~isempty(sceneProcess) && sceneProcess.isAlive(), sceneProcess.destroyForcibly(); end
        slModel = 'UR5e_cosim_live';          % (tên riêng: tránh ghi đè biến mdl của ô "Mạng nhận diện")
        if bdIsLoaded(slModel) && ~strcmp(get_param(slModel,'SimulationStatus'),'stopped')
            try, set_param(slModel,'SimulationCommand','stop'); catch, end
        end
    end

    function checkStop()
        drawnow limitrate;
        if stopRequested, error('UR5e:UserStop','Nguoi dung da dung mo phong.'); end
    end

    function [rc,msg] = makeSceneCancelable(dx,dy,yaw,k)
        args = {PYTHON,fullfile(root,'make_scene.py'),'--dx',num2str(dx,16),'--dy',num2str(dy,16), ...
            '--yaw',num2str(yaw,16),'--net','--k',num2str(k),'--out',fullfile(root,'ra')};
        cmd = java.util.ArrayList;
        for ii = 1:numel(args), cmd.add(java.lang.String(args{ii})); end
        pb = java.lang.ProcessBuilder(cmd);
        pb.environment().put('PYTHONIOENCODING','utf-8');
        logfile = fullfile(live,'make_scene_output.txt');
        pb.redirectErrorStream(true);
        pb.redirectOutput(java.io.File(logfile));
        sceneProcess = pb.start();
        while sceneProcess.isAlive()
            pause(0.05);
            if stopRequested, sceneProcess.destroyForcibly(); end
        end
        rc = double(sceneProcess.exitValue());
        sceneProcess = [];
        checkStop();
        msg = fileread(logfile,'Encoding','UTF-8');
    end

    % ================= chạy =================
    function go(~,~)
        if busy, return; end
        dx = ed{1}.Value; dy = ed{2}.Value; yaw = ed{3}.Value; rgb_ = nan(1,3); tStart_ = now;
        busy = true; stopRequested = false; btnStop.Enable = 'on'; btnGo.Enable = 'off'; btnGo.Text = 'ĐANG CHẠY ...'; btnGo.BackgroundColor = GREY;
        kRes.Text = '...'; kRes.FontColor = GREY; kL.Text = '-'; kR.Text = '-'; kT.Text = '-'; t0 = tic;
        stage = 'Chuẩn bị dữ liệu';
        try
            if ~exist(live,'dir'), mkdir(live); end
            runId = java.util.UUID.randomUUID();
            writeRunToken(char(runId.toString()));
            for file = {'frame.ok','resp.ok','resp.mat','planning.flag'}
                f = fullfile(live,file{1}); if exist(f,'file') == 2, delete(f); end
            end
            tf_ = fullfile(live,'timing.csv'); if exist(tf_,'file') == 2, delete(tf_); end
            wf_ = fullfile(live,'warn.txt'); if exist(wf_,'file') == 2, delete(wf_); end
            lf_ = fullfile(live,'lan_doan.csv'); if exist(lf_,'file') == 2, delete(lf_); end
            mf_ = fullfile(root,'ra','make_scene_metrics.csv'); if exist(mf_,'file') == 2, delete(mf_); end
            try, evalin('base','clear R_cosim'); catch, end
            tmark('GUI: bam GAP VAI');
            addlog(sprintf('Vải: dx=%g dy=%g yaw=%g | câu lệnh: %s',dx,dy,yaw,strtrim(edCmd.Value)));
            setenv('YUMI_DIR',fullfile(DOAN,'dean_yumi'));
            setenv('HF_HUB_OFFLINE','1');
            setenv('TRANSFORMERS_OFFLINE','1');
            setenv('PYTHONPATH',strjoin({fullfile(DOAN,'rl_gapvai'),fullfile(DOAN,'bifold'),fullfile(DOAN,'dean_yumi')},pathsep));
            checkStop();
            rgb_ = colRGB(ddCol.Value,:); if ddCol.Value == 8, rgb_ = 0.15 + 0.8*rand(1,3); rgb_(randi(3)) = 0.6 + 0.4*rand; end     % mau vai gui cho camera
            fid = fopen(fullfile(live,'color.txt'),'w'); fprintf(fid,'%.3f %.3f %.3f',rgb_); fclose(fid);
            addlog(sprintf('Màu vải (RGB): %.2f %.2f %.2f (%s)',rgb_,colNames{ddCol.Value}));
            fid = fopen(fullfile(live,'text.txt'),'w'); fprintf(fid,'%s',strtrim(edCmd.Value)); fclose(fid);     % cau lenh gui cho BiFold (chi dung khi model la bifold_sig.pt)
            if ~serverAlive()
                stage = 'Khởi động camera và BiFold';
                addlog('Khởi động máy chủ camera + BiFold (cửa sổ riêng, ~10-30 s)...'); tmark('GUI: khoi dong may chu camera');
                srv = fullfile(root,'camera_server.py');
                if ispc, system(sprintf('start "May chu camera BiFold" cmd /k ""%s" "%s""',PYTHON,srv));
                else, system(sprintf('"%s" "%s" > "%s" 2>&1 &',PYTHON,srv,fullfile(live,'server.log'))); end
                tw = tic; while ~serverAlive(), pause(0.1); checkStop(); if toc(tw) > 180, error('UR5e:CameraTimeout','Camera và BiFold chưa sẵn sàng sau 180 giây.'); end, end
                refresh(false); addlog('Máy chủ camera đã sẵn sàng.'); tmark('GUI: may chu camera san sang');
            end
            addlog('Đặt vải ở vị trí mới (tạo cảnh, ~20 s)...'); tmark('GUI: tao canh (make_scene) bat dau');
            stage = 'Tạo cảnh và đặt vải';
            [rc,msg] = makeSceneCancelable(dx,dy,yaw,kmap_(ddCmd.Value));
            if rc ~= 0
                reason = regexp(msg,'(?m)^BIFOLD_ERROR: ([^\r\n]+)','tokens','once');
                if ~isempty(reason)
                    stage = 'Kiểm tra dự đoán BiFold';
                    error('UR5e:BiFoldPredictionRejected','%s',reason{1});
                end
                lines = regexp(strtrim(msg),'\r?\n','split');
                detail = strtrim(lines{end});
                if isempty(detail)
                    detail = sprintf('Tiến trình tạo cảnh kết thúc với mã %d và không ghi chi tiết lỗi.',rc);
                end
                error('UR5e:SceneFailed','%s',detail);
            end
            tmark('GUI: tao canh xong');
            try, lg_ = strsplit(fileread(fullfile(root,'ra','make_scene.log')),newline); for i_ = 1:numel(lg_), if startsWith(lg_{i_},'cau lenh') || startsWith(lg_{i_},'mau vai'), addlog(['BiFold NHẬN -> ' lg_{i_}]); end, end, catch, end     % cau + mau BiFold thuc su nhan luc lap ke hoach
            addlog('Chạy Simulink: BiFold -> quỹ đạo -> mô-men Newton-Euler -> hai tay gấp.');
            checkStop();
            stage = 'Đồng mô phỏng Simulink–MuJoCo';
            build_cosim_vuong('PlanDir',fullfile(root,'ra'),'Run',true,'Live',true, ...
                'StopRequested',@() stopRequested);
            checkStop();
            stage = 'Đọc và lưu kết quả';
            tmark('GUI: Simulink xong');
            addlog(sprintf('Xong sau %.0f s.',toc(t0)));
            showTimeline();
            showResults();
            try
                rNewton = evalin('base','R_cosim');
                if isfield(rNewton,'newton')
                    addlog(sprintf('Newton-Euler: RMS bám %.3f độ | tau cấp đỉnh %.2f N·m', ...
                        rNewton.newton.rms_deg,rNewton.newton.applied_peak_Nm));
                end
            catch
            end
            if exist(wf_,'file') == 2
                wt_ = strtrim(readWarning(wf_));
                if ~isempty(wt_)
                    addlog(['CẢNH BÁO · ' strrep(wt_,newline,' | ')]);
                    try, uialert(fig,wt_,'Cảnh báo mô phỏng','Icon','warning'); catch, end
                end
            end
            ghi_nhat_ky_gap(root,DOAN,'da_gap','',ddCmd.Value,ddCmd.Items{ddCmd.Value},kmap_(ddCmd.Value),dx,dy,yaw,rgb_,edCmd.Value,toc(t0),tStart_);
        catch ME
            if stopRequested || strcmp(ME.identifier,'UR5e:UserStop')
                kRes.Text = 'ĐÃ DỪNG'; kRes.FontColor = ORANGE;
                addlog('Đã dừng mô phỏng. Bấm GẤP VẢI để bắt đầu lại.');
            else
                em_ = ME.message;
                marker = regexp(em_,'May chu camera bao loi:\s*','end','once');
                if ~isempty(marker)
                    em_ = strtrim(em_(marker+1:end));
                    if startsWith(em_,'BiFold:')
                        stage = 'Kiểm tra dự đoán BiFold';
                    else
                        stage = 'Lập kế hoạch quỹ đạo';
                    end
                end
                em_ = sprintf('Khâu gặp lỗi: %s\nNguyên nhân hoặc chi tiết lỗi: %s',stage,em_);
                addlog(['ĐÃ DỪNG · ' strrep(em_,newline,' | ')]); disp(getReport(ME));
                ghi_nhat_ky_gap(root,DOAN,'dung_loi',em_,ddCmd.Value,ddCmd.Items{ddCmd.Value},kmap_(ddCmd.Value),dx,dy,yaw,rgb_,edCmd.Value,toc(t0),tStart_);
                kRes.Text = 'DỪNG DO LỖI'; kRes.FontColor = RED;
                try, uialert(fig,em_,'Lỗi mô phỏng','Icon','error'); catch, end
            end
        end
        if stopRequested, try, writeRunToken('IDLE'); catch, end, end
        busy = false;
        if isvalid(fig)
            btnStop.Enable = 'off'; btnGo.Enable = 'on'; btnGo.Text = '▶  GẤP VẢI'; btnGo.BackgroundColor = GREEN; refresh(true);
        end
    end

    function message = readWarning(path)
        fid = fopen(path,'rb');
        if fid < 0, message = ''; return; end
        fileCleanup = onCleanup(@() fclose(fid));
        message = native2unicode(fread(fid,Inf,'*uint8').','UTF-8');
    end
end
