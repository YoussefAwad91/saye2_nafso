function testTransport()
p=fileparts(mfilename('fullpath'));
cases=jsondecode(fileread(fullfile(p,'transport_oracle.json')));
t=rosamr.HarshTransport(23);
cfg=rosamr.config(2,'Harsh',23,'filter','plain');
drive=rosamr.DriveCommands(cfg.diff_drive_controller_node);
err=0;
for k=1:numel(cases)
    z=cases(k); sent=zeros(0,2); driven=zeros(0,2);
    if ~isempty(z.yaw), drive.yaw=z.yaw; end
    if z.start || z.stop
        sent=[sent;reshape(t.stop(z.t,z.stop),[],2)];
    end
    if z.frame, assert(t.image(z.t)==z.forward); end
    if ~isempty(z.tx), sent=[sent;reshape(t.command(z.t,z.stamp,z.tx'),[],2)]; end
    if ~isempty(z.body), driven=[driven;drive.command(z.t,z.body')]; end
    if mod(k-1,10)==0, driven=[driven;reshape(drive.watchdog(z.t),[],2)]; end
    sent=[sent;t.drain(z.t)];
    expected=z.outputs; d=z.drive;
    if isempty(expected), expected=zeros(0,2); end
    if isempty(d), d=zeros(0,2); end
    assert(isequal(size(sent),size(expected)) && isequal(size(driven),size(d)));
    err=max([err,abs(sent(:)-expected(:))',abs(driven(:)-d(:))']);
end
assert(err<1e-11);
fprintf('PASS Harsh FIFO, camera slots, diff-drive and watchdog: %d ticks, max delta %.3g\n',numel(cases),err);
end
