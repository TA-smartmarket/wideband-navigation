function build_trolley_core
% Build the same portable C++ core used by firmware and Python.
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
sources = dir(fullfile(root,'navigation_core','src','*.cpp'));
files = fullfile({sources.folder},{sources.name});
headers = dir(fullfile(root,'navigation_core','include','navigation','*.hpp'));
gateway = fullfile(here,'trolley_core_mex.cpp');
binary = dir(fullfile(here,['trolley_core_mex.' mexext]));
gatewayInfo = dir(gateway);
if ~isempty(binary) && binary.datenum >= max([sources.datenum headers.datenum gatewayInfo.datenum])
    return
end
clear trolley_core_mex
mex('-R2018a','COMPFLAGS=$COMPFLAGS /std:c++17', ...
    ['-I' fullfile(root,'navigation_core','include')],gateway,files{:}, ...
    '-outdir',here,'-output','trolley_core_mex');
end
