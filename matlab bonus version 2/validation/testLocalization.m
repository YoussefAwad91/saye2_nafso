function testLocalization()
folder=fileparts(mfilename('fullpath'));
data=jsondecode(fileread(fullfile(folder,'localization_oracle.json')));
c=struct('initial',[.15,-.2,0],'wheel_radius_m',.0425,'wheel_track_m',.183, ...
    'encoder_cpr',453.2,'sensor_timeout_sec',.5);
for mode={'filter','wheels'}
    c.position_from=mode{1};
    loc=rosamr.Localization(c);
    fixture=data.(mode{1});
    n=0; error=zeros(1,2);
    for row=fixture.events'
        if row(3)~=0
            loc.enqueue(row(1),row(2),row(3),row(4:6)');
        else
            out=loc.publish(row(1));
            n=n+1;
            expected=fixture.outputs(n);
            assert(~isempty(out)==expected.published && loc.invalid==expected.invalid);
            error=max(error,[max(abs(loc.filter.state-expected.state)), ...
                max(abs(loc.filter.P-expected.P),[],'all')]);
        end
    end
    assert(all(error<1e-12));
    fprintf('PASS localization %s: %d publications/checks, max state %.3g, covariance %.3g\n', ...
        mode{1},n,error);
end
end
