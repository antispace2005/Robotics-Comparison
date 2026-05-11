% Read the .m file and open it as a live script
filepath = 'CompareMethod1And2.m';
matlab.internal.liveeditor.openAsLiveCode(fileread(filepath));

% Optional: Save it automatically
activeDoc = matlab.desktop.editor.getActive();
activeDoc.saveAs(strrep(filepath, '.m', '.mlx'));