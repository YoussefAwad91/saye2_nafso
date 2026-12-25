function h=solid(parent,b,rgb,varargin)
% Rectangular solid, bounds are [xmin xmax ymin ymax zmin zmax].
xyz=b([1 3 5;2 3 5;2 4 5;1 4 5;1 3 6;2 3 6;2 4 6;1 4 6]);
h=patch('Parent',parent,'Vertices',xyz,'Faces',[4 3 2 1;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8], ...
    'FaceColor',rgb,'EdgeColor','none','FaceLighting','none','HandleVisibility','off',varargin{:});
end
