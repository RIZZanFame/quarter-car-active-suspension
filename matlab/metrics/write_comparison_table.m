function write_comparison_table(T,p,tab)
%WRITE_COMPARISON_TABLE Keep report rows tied to the unrounded CSV.
fid = fopen(fullfile(tab,'comparison_rows.tex'),'w');
assert(fid>=0,'Cannot open comparison table.');
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
for key = ["bump","random","course20","stress"]
    v = T(strcmp(T.Design,'shared') & strcmp(T.Window,'full') & ...
        T.Mass_kg==p.ms & strcmp(T.Road,key),:);
    assert(height(v)==4);
    labels = {'Passive','PID','LQR','MPC'};
    for j=1:4
        assert(strcmpi(labels{j},v.Controller{j}));
        fprintf(fid,'%s & %s & %.3f & %.2f & %.1f & %.0f & %.0f & %.0f & %.0f %s\n', ...
            char(key),labels{j},v.rms_accel(j),v.peak_accel(j),1000*v.max_travel(j), ...
            v.rms_tyre_load(j),v.min_total_load(j),v.rms_force(j),v.peak_force(j),'\\');
    end
    if key~="stress", fprintf(fid,'%s\n','\midrule'); end
end
end
