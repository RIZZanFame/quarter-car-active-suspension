function make_figures(results_dir,p)
%MAKE_FIGURES Recreate the common comparisons from run_all's raw results.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if nargin<1, results_dir = fullfile(root,'results'); end
S = load(fullfile(results_dir,'comparison.mat'));
if nargin<2, p = S.p; end
assert(isequal(p,S.p),'Mismatch between settings and saved run.');
folder = fullfile(root,'report','figures');
L = S.logs; T = S.T; F = S.F;
colors = [.25 .31 .39; .82 .29 .08; .03 .35 .69; .02 .52 .38];
names = {'Passive','PID','LQR','MPC'};
styles = {':','-','-','--'};
shared = strcmp(T.Design,'shared') & strcmp(T.Window,'full');
nominal = shared & T.Mass_kg==p.ms;

f = canvas();
for k=1:4
    b=L.bump{k}; plot(b.t,b.accel,styles{k},'Color',colors(k,:),'LineWidth',1.8);
end
xlim([.9 2.4]); xlabel('Time (s)'); ylabel('Body acceleration (m/s^2)');
legend(names,'Location','northeast'); finish(f,folder,'bump_accel_all');

f = canvas();
tl = tiledlayout(f,1,3,'TileSpacing','compact','Padding','compact');
for j=2:4
    ax=nexttile(tl); b=L.stress{j};
    plot(ax,b.t,b.force_requested/1000,':k',b.t,b.force_applied/1000,'LineWidth',1.6);
    grid on; xlim([.95 1.65]); title(names{j}); xlabel('Time (s)');
    if j==2, ylabel('Force (kN)'); legend('Requested','Applied','Location','southeast'); end
end
finish(f,folder,'bump_force');

f=canvas();
tl=tiledlayout(f,2,1,'TileSpacing','compact','Padding','compact');
for j=1:2
    ax=nexttile(tl); hold(ax,'on'); grid on;
    for k=1:4
        y=F{:,2*k+j-1};
        plot(ax,F.Hz,20*log10(y),styles{k},'Color',colors(k,:),'LineWidth',1.8);
    end
    set(ax,'XScale','log','XTick',[.2 .5 1 2 5 10 20]); xlim([.2 20]);
    if j==1
        ylabel('Travel gain (dB)');
        legend({'Passive','PID','LQR','Free MPC'},'Location','northwest','NumColumns',2);
    else
        ylabel('Acceleration gain (dB)'); xlabel('Frequency (Hz)');
    end
end
finish(f,folder,'freq_bode_all');

f=canvas(); r=S.roads.course20;
plot(r.t*20,1e3*r.zr,'Color',colors(3,:),'LineWidth',1);
xline(p.course.edges(2:end-1),':'); ylim([-55 70]); xlim([0 480]);
for k=1:5
    text(mean(p.course.edges(k:k+1)),59,p.course.sections{k},'HorizontalAlignment','center');
end
xlabel('Distance (m)'); ylabel('Road height (mm)'); finish(f,folder,'course');

v=T(nominal & strcmp(T.Road,'random'),:);
panels(folder,'road_rms_all',names,colors,[v.rms_accel v.rms_tyre_load v.rms_force], ...
    {'Body RMS (m/s^2)','Tyre RMS (N)','Force RMS (N)'});
v=T(nominal & strcmp(T.Road,'stress'),:);
panels(folder,'saturation_all',names,colors,[100*v.saturation_fraction v.recovery_time v.min_total_load], ...
    {'At limit (%)','Recovery (s)','Min. load (N)'});
v=T(nominal & strcmp(T.Road,'bump'),:);
panels(folder,'bump_metrics',names,colors,[v.rms_accel v.max_travel*1000 v.min_total_load], ...
    {'Body RMS (m/s^2)','Peak travel (mm)','Min. load (N)'});
f=canvas(); v=T(shared & strcmp(T.Road,'random'),:);
b=bar(p.ms*p.test.mass_factors,reshape(v.rms_accel,4,[])');
for k=1:4, b(k).FaceColor=colors(k,:); end
xticks(p.ms*p.test.mass_factors); ylabel('RMS body acceleration (m/s^2)'); xlabel('Sprung mass (kg)');
legend(names,'Location','northoutside','Orientation','horizontal'); finish(f,folder,'mass_uncertainty');

f=canvas(); v=T(strcmp(T.Road,'course20') & T.Mass_kg==p.ms & strcmp(T.Window,'full'),:);
b=bar(reshape(v.rms_accel,4,2)); b(1).FaceColor=colors(3,:); b(2).FaceColor=colors(4,:);
xticks(1:4); xticklabels(names); ylabel('RMS body acceleration (m/s^2)');
legend('Shared cost','Individual search','Location','northoutside','Orientation','horizontal');
finish(f,folder,'course_tuning');

f=canvas(); v=S.sweep(strcmp(S.sweep.Controller,'lqr'),:);
plot(v.Travel_mm,v.CourseRMS_m_s2,'o-','LineWidth',2,'Color',colors(3,:));
plot(v.Travel_mm(v.Selected),v.CourseRMS_m_s2(v.Selected),'o','MarkerFaceColor',colors(2,:),'MarkerSize',10);
legend({'Design candidates','Selected'},'Location','northeast');
xlabel('Peak suspension travel (mm)'); ylabel('RMS body acceleration (m/s^2)');
finish(f,folder,'lqr_tuning');

f=canvas(); tl=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(tl); semilogx(ax,F.Hz,20*log10(F.ForceTravel_m_N),'LineWidth',1.5);
xlim([.2 20]); ylim([-145 -70]); grid on; xlabel('Frequency (Hz)'); ylabel('Compliance (dB re 1 m/N)');
ax=nexttile(tl,3); semilogx(ax,F.Hz,F.ForcePhase_deg,'LineWidth',1.5);
xlim([.2 20]); grid on; xlabel('Frequency (Hz)'); ylabel('Phase (deg)');
ax=nexttile(tl,2,[2 1]); hold(ax,'on'); grid on; pl=build_plant(p);
gains = [0 logspace(1,6,260)];
z = zeros(4,numel(gains));
for k=1:numel(gains)
    z(:,k)=eig(pl.A-gains(k)*pl.B*pl.C_travel);
end
plot(ax,real(z(:)),imag(z(:)),'.','Color',colors(3,:));
z=eig(pl.A); plot(real(z),imag(z),'kx','LineWidth',2);
plot([0 0],[-1 1]*sqrt(p.kt/(p.ms+p.mu)),'o','Color',colors(2,:),'LineWidth',1.5);
xlabel('Real part (1/s)'); ylabel('Imaginary part (rad/s)'); ylim([-180 180]);
finish(f,folder,'plant_locus');
end

function f=canvas()
f=figure('Visible','off','Color','w','Position',[20 20 880 395]);
if isprop(f,'Theme'), theme(f,'light'); end
axes(f); hold on; grid on;
end

function panels(folder,name,labels,colors,Y,titles)
f=canvas(); tl=tiledlayout(f,1,3,'TileSpacing','compact','Padding','compact');
for j=1:3
    ax=nexttile(tl); b=bar(ax,Y(:,j),'FaceColor','flat','EdgeColor','none');
    b.CData=colors; xticks(1:4); xticklabels(labels); title(titles{j}); grid on;
end
finish(f,folder,name);
end

function finish(f,folder,name)
set(findall(f,'Type','axes'),'FontSize',13,'Box','off','XColor',[.12 .18 .23],'YColor',[.12 .18 .23]);
exportgraphics(f,fullfile(folder,['fig_' name '.pdf']),'ContentType','vector','BackgroundColor','white');
close(f);
end
