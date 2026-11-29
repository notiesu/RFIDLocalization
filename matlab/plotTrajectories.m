% Plot the true tag trajectory and the reader's initial position.
% Run after a simulation has placed trackingLog in the Workspace.
entries=trackingLog.entries;
truth=nan(numel(entries),2);
for k=1:numel(entries)
    e=entries{k};
    truth(k,:)=[e.trueTag.position.x,e.trueTag.position.y];
end

reader=entries{1}.reader.position;
figure('Name','Tag trajectories','NumberTitle','off','Color','white',...
    'WindowStyle','normal','Units','pixels','Position',[100 100 800 800]);
h=plot(truth(:,1),truth(:,2));
hold on
% Show motion over each group of 10 timesteps (1 s for the supplied cases).
indices=1:10:numel(entries)-1;
next=min(indices+10,numel(entries));
quiver(truth(indices,1),truth(indices,2),...
    truth(next,1)-truth(indices,1),truth(next,2)-truth(indices,2),0,...
    'Color',h.Color,'MaxHeadSize',0.6,'HandleVisibility','off');
r=plot(reader.x,reader.y,'ko','MarkerFaceColor','black');
legend([h;r],{'True tag trajectory','Reader initial position'},...
    'TextColor','black','Color','white','EdgeColor','black');
axis equal; grid on
points=[truth;reader.x,reader.y];
lower=min(points,[],1); upper=max(points,[],1);
% Equal axis ranges preserve geometry in a square plot, with 10% padding.
center=(lower+upper)/2;
halfRange=0.6*max([upper-lower,0.1]);
xlim(center(1)+[-halfRange halfRange]);
ylim(center(2)+[-halfRange halfRange]);
xlabel('x (m)','Color','black'); ylabel('y (m)','Color','black');
title('Tag trajectories','Color','black');
set(gca,'Color','white','XColor','black','YColor','black','FontSize',12,...
    'Units','normalized','Position',[0.16 0.16 0.78 0.78]);
pbaspect([1 1 1]);
