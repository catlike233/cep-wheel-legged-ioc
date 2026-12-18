function audit = validate_cases(includeRepeats)
%VALIDATE_CASES Re-integrate the base comparisons and optionally Table 3.
%   validate_cases() checks 14 runs. validate_cases(true) adds 80 repeats.
if nargin<1, includeRepeats = false; end
folder = fullfile(fileparts(mfilename('fullpath')),'..','metrics');
files = ["tableB3","tableB4"];
if includeRepeats, files(end+1)="paired_runs"; end
audit = table;
for name = files
    ref = readtable(fullfile(folder,name+".csv"),"TextType","string");
    for k=1:height(ref)
        row=ref(k,:);
        trial=0;
        if name=="paired_runs", trial=row.trial_id; end
        r=simulate_case(row.scenario,row.controller,trial);
        m=r.metrics;
        if name=="tableB4" && ~row.completed
            assert(~m.completed && ~isempty(r.failure_state),"Expected A3 exit was not observed.");
            observed=[r.time_s(end), r.failure_time_s, rad2deg(r.failure_state(3))];
            reference=[row.last_valid_s,row.failure_time_s,row.failure_pitch_deg];
        else
            assert(m.completed,"Unexpected incomplete run.");
            observed=[m.pitch_rms_deg,m.control_energy_Nm2s];
            reference=[row.pitch_rms_deg,row.effort_Nm2s];
            if name=="tableB3"
                observed=[observed,m.pitch_peak_deg,m.position_rms_m,m.torque_rms_Nm];
                reference=[reference,row.pitch_peak_deg,row.position_rms_m,row.torque_rms_Nm];
            elseif name=="tableB4"
                observed=[observed,m.pitch_peak_deg,r.time_s(end)];
                reference=[reference,row.pitch_peak_deg,row.horizon_s];
            else
                observed=[observed,m.position_rms_m,m.normalized_state_ise];
                reference=[reference,row.position_rms_m,row.state_ise_s];
            end
        end
        d=max(abs(reference-observed)./max(1,abs(reference)));
        assert(isfinite(d),"Nonfinite comparison.");
        audit=[audit; table(name,row.scenario,row.controller,trial,d,...
            'VariableNames',{'set','scenario','controller','repeat','max_scaled_error'})]; %#ok<AGROW>
        fprintf('%s %s %s %d   %.3g\n',name,row.scenario,row.controller,trial,d);
    end
end
fprintf("Integrated %d runs. Largest scaled error = %.5g\n",height(audit),max(audit.max_scaled_error));
assert(all(audit.max_scaled_error<1e-4),"One or more comparisons exceed the numerical tolerance.");
end
