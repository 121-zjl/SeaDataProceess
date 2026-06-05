filename = '00027.dat';


fid = fopen(filename, 'rb');
raw = fread(fid, 512, 'uint8');
fclose(fid);

for i = 1:16:length(raw)
    bytes = raw(i:min(i+15,end));
    fprintf('%08X  ', i-1);
    fprintf('%02X ', bytes);
    fprintf('\n');
end