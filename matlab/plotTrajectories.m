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
    'WindowStyle','normal','Units','pixels','Position',[100 100 840 620]);
h=plot(truth(:,1),truth(:,2),'Color',[0 0.447 0.741],'LineWidth',1.5);
hold on
% Show motion over each group of 10 timesteps (1 s for the supplied cases).
indices=1:10:numel(entries)-1;
next=min(indices+10,numel(entries));
quiver(truth(indices,1),truth(indices,2),...
    truth(next,1)-truth(indices,1),truth(next,2)-truth(indices,2),0,...
    'Color',h.Color,'MaxHeadSize',0.6,'HandleVisibility','off');
plot(reader.x,reader.y,'ko','MarkerFaceColor','black');
axis equal; grid on
xlim([-2 12]); ylim([0 10]);
xlabel('x (m)','Color','black'); ylabel('y (m)','Color','black');
set(gca,'Color','white','XColor','black','YColor','black','FontSize',12,...
    'Units','normalized','Position',[0.10 0.12 0.87 0.85]);
pbaspect('auto'); title(''); legend off;
