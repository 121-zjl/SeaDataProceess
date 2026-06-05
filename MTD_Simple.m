function RD_result = MTD_Simple(PC_result,PulseNum,RangeCellNum,Para)
%这个程序用于形成13个固定的波束
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%函数名    MTD
%输入参数  MTI_result： 13个波束MTI输出
%输出参数  RD_result： 距离多普勒平面，为了节省计算时间，先只处理主波束的回波             
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%生成窗函数矩阵

win = hamming(size(PC_result,3));
% win = blackman(size(PC_result,3));

win_mat=repmat(win,1,size(PC_result,2));
RD_result=zeros(Para.Beam_Num,PulseNum,RangeCellNum);
for beam_id=1:1:Para.Beam_Num
    beam_current=squeeze(PC_result(beam_id,:,:));%取出一个波束的数据
    beam_current_trans=beam_current.';
%下面注释掉的写法应该不对，fftshift是对二维矩阵的处理，并不是我们想要的每列处理    
%     RD_result(beam_id,:,:)=fftshift(fft(beam_current_trans.*win_mat));
 RD_result(beam_id,:,:)=fftshift(fft(beam_current_trans.*win_mat),1);
end
