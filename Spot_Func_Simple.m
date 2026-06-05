function [Spot_Out_Struct,DP,NJ_array,error_flg] =  Spot_Func_Simple(MTI_result,Para,inputBuf,Doppler_th,Range_th,Azimuth_th,MTD_Length,RangeStart_Km,MaxSpotNum,Fs,N_Matrix)
    
    %%%%%%%%%%%%%%%%%%%%%%% Function Parametre %%%%%%%%%%%%%%%%%%%%%%%    
    % inputBuf----估角节点输出的结构体，有四个域，示例如下：
        %                    SpotNum: 5--------------点迹个数
        %         SpotCoordinate: [5x2 double]-------点迹R-D坐标
        %            AzimuthEsti: [5x1 double]-------每个点迹的估计方位角     
        %           MaxAmp13Beam: [5x1 double]-------每个点迹在13波束中的最大输出幅度  
    % Spot_Out_Struct----凝聚节点输出的结构体，有四个域，示例如下：
        %                          SpotNum: 3--------------凝聚后的点迹个数
        %        range: [12.2694 14.2989 16.2823]-------每个点迹的相对距离（Km）  
        %     velocity: [45.5135 62.7558 34.8082]-------每个点迹的速度估计值（m/s）    
        %          angle: [0.3364 2.7181 -6.0421]-------每个点迹的角度估计值（度）        
    % Doppler_th----多普勒通道凝聚门限    
    % Range_th-----距离单元凝聚门限
    % Azimuth_th-----角度凝聚门限
    % MTD_Length-----MTD长度    
    
%     if(BeamNum ~= size(inputBuf,1)| PulseCumNum ~= size(inputBuf,2) | RangeCellNum ~= size(inputBuf,3))%校验数据维度是否正确
%         error_flg = 1
%         outputBuf = 0;
%         return;
%     else
%         error_flg = 0
%     end
        
    Tmp_Spot_AfterNingju_range = zeros(1,MaxSpotNum);  %得到凝聚后的点迹距离￥￥￥￥￥￥￥￥           
    Tmp_Spot_AfterNingju_velocity=  zeros(1,MaxSpotNum);%得到凝聚后的点迹速度￥￥￥￥￥￥￥￥   
    Tmp_Spot_AfterNingju_angle =   zeros(1,MaxSpotNum);%得到凝聚后的点迹角度￥￥￥￥￥￥￥￥   
    Tmp_Spot_AfterNingju_amp =   zeros(1,MaxSpotNum);%得到凝聚后的点迹角度￥￥￥￥￥￥￥￥   
    Tmp_Spot_AfterNingju_Beam_index = zeros(1,MaxSpotNum);%得到凝聚后的波束号￥￥￥￥￥￥￥￥
    doppler_spectrum=zeros(MaxSpotNum,MTD_Length);% 微多普勒谱矩阵
    N=ones(1,MaxSpotNum);
    error_flg = 0;

    %--------------------------常用参量------------------------
    c_speed = 3e8;                  %光速 
    fc = Para.f0*1e6;                     %载频
    PRI = Para.PRI*1e-6;                  %重复频率
    %--------------------------常用参量-------------------------
    
      %---------Spot_Out_Struct输出赋初值---------
      Spot_Out_Struct.SpotNum = 0;  
      Spot_Out_Struct.range = 0;
      Spot_Out_Struct.velocity = 0;
      Spot_Out_Struct.angle = 0;
      Spot_Out_Struct.amp = 0;
%     Ini_SP.SpotDoppler = 0;%得到多普勒坐标￥￥￥￥￥￥￥￥
%     Ini_SP.SpotRange = aaa(:,2);  %得到距离坐标￥￥￥￥￥￥￥￥
%     Ini_SP.SpotAmp = inputBuf.MaxAmp13Beam;       %得到点迹幅度￥￥￥￥￥￥￥￥
%     Ini_SP.SpotAzimuth = inputBuf.AzimuthEsti;    %得到方位估计角￥￥￥￥￥￥￥￥
%     Ini_SP.SpotNJflag = zeros(1,Spotnum);         %置位未凝聚标志--0--￥￥￥￥￥￥￥￥
    %







    if(inputBuf.SpotNum>0)
        
    [Y,I]=sort(inputBuf.MaxAmp13Beam,2,'descend');
    inputBuf_sort.SpotNum=inputBuf.SpotNum;
    inputBuf_sort.MaxAmp13Beam(1:inputBuf.SpotNum)=inputBuf.MaxAmp13Beam(I);
    inputBuf_sort.AzimuthEsti(1:inputBuf.SpotNum)=inputBuf.AzimuthEsti(I);
    inputBuf_sort.Max_index(1:inputBuf.SpotNum)=inputBuf.Max_index(I);
    inputBuf_sort.velocity(1:inputBuf.SpotNum)=inputBuf.SpotCoordinate(I,1);
    inputBuf_sort.range(1:inputBuf.SpotNum)=inputBuf.SpotCoordinate(I,2);        
        
        Spotnum = inputBuf_sort.SpotNum;
%         Orig_Spot_Struct.SpotNum = Spotnum;    %拷贝得到点迹个数￥￥￥￥￥￥￥￥     
%         aaa = inputBuf_sort.SpotCoordinate;
%         Orig_Spot_Struct.velocity = aaa(:,1);%得到多普勒坐标￥￥￥￥￥￥￥￥
%         Orig_Spot_Struct.range = aaa(:,2);  %得到距离坐标￥￥￥￥￥￥￥￥
%         Orig_Spot_Struct.amp = inputBuf.MaxAmp13Beam;     %得到点迹幅度￥￥￥￥￥￥￥￥
%         Orig_Spot_Struct.angle = inputBuf.AzimuthEsti;    %得到方位估计角￥￥￥￥￥￥￥￥
%         Orig_Spot_Struct.flag = zeros(1,Spotnum);         %置位未凝聚标志--0--￥￥￥￥￥￥￥￥

        Orig_Spot_velocity =  inputBuf_sort.velocity;   %     
        Orig_Spot_range = inputBuf_sort.range;          %        
        Orig_Spot_amp = inputBuf_sort.MaxAmp13Beam;     %        
        Orig_Spot_angle = inputBuf_sort.AzimuthEsti;    %
        Orig_Spot_Beam_index = inputBuf_sort.Max_index;
        Orig_Spot_flag = zeros(1,Spotnum);              %      
        
%         Tmp_Spot_AfterNingju = 
        %-----------------Variables----------------
        Ini_Get = 0;		%是否已经获得起始凝聚点参数，0----未获得，1-----已获得
        flag_set_sum = 0;	%已经凝聚完毕的总点数，flag_set_sum == Spotnum时表示已经凝聚完毕，否则还要继续凝聚过程
        Judge_SameSP = 0;	%表示是否在同一凝聚区
        SP_num_afterNingJu=0;%表示凝聚后的点迹数目

        Sum_Amp = 0.0;	%表示递推求精的幅度和
        velocity_NJ = 0.0;%表示凝聚求精后的速度
        range_NJ = 0.0;	%表示凝聚求精后的距离
        angle_NJ = 0.0;	%表示凝聚求精后的角度
        amp_NJ=0.0;%表示凝聚后幅度
        velocity_get = 0.0;%表示新取的点迹速度
        range_get = 0.0;	%表示新取的点迹距离
        angle_get = 0.0;	%表示新取的点迹角度
        amp_get = 0.0;	%表示新取的点迹幅度		
        
        %-----------------凝聚过程----------------        
	
        while(flag_set_sum<Spotnum)%直到所有点迹凝聚完毕
            NJ_cnt=0;%单个目标包含目标点的技术
            for spot_cnt = 1:1:Spotnum

                if(Orig_Spot_flag(spot_cnt) == 0)%该点迹还未被凝聚

                    if(Ini_Get==0)%还未获得初始值

                        %拷贝当前点迹信息作为初始值
                        Ini_SP.velocity = Orig_Spot_velocity(spot_cnt);
                        Ini_SP.range = Orig_Spot_range(spot_cnt);
                        Ini_SP.angle = Orig_Spot_angle(spot_cnt);
                        Ini_SP.amp = Orig_Spot_amp(spot_cnt);
                        Ini_SP.Beam_index = Orig_Spot_Beam_index(spot_cnt);
                        %设定递推求精初始值
                        velocity_NJ = Ini_SP.velocity;
                        range_NJ = Ini_SP.range;
                        angle_NJ = Ini_SP.angle;
                        amp_NJ = Ini_SP.amp;
                        Beam_index_NJ = Ini_SP.Beam_index;
                        Sum_Amp = Ini_SP.amp;

                        %重置初始值获得信息为已获得
                        Ini_Get = 1;
                        %更新已凝聚点迹数目和总的凝聚后点迹数目
                        flag_set_sum = flag_set_sum + 1;
                        SP_num_afterNingJu = SP_num_afterNingJu + 1;
                        %重置已经凝聚标志
                        Orig_Spot_flag(spot_cnt) = 1;
                        NJ_cnt=NJ_cnt+1;
                        NJ_array(SP_num_afterNingJu).angle(NJ_cnt)=Ini_SP.angle;
                        NJ_array(SP_num_afterNingJu).range(NJ_cnt)=Ini_SP.range;
                        NJ_array(SP_num_afterNingJu).velocity(NJ_cnt)=Ini_SP.velocity;
                        NJ_array(SP_num_afterNingJu).amp(NJ_cnt)=Ini_SP.amp;
                        NJ_array(SP_num_afterNingJu).Beam_index(NJ_cnt)=Ini_SP.Beam_index;
                    else%已经获得初始值

                        %获得新点迹的参数
                        velocity_get = Orig_Spot_velocity(spot_cnt);
                        range_get = Orig_Spot_range(spot_cnt);
                        angle_get = Orig_Spot_angle(spot_cnt);
                        amp_get = Orig_Spot_amp(spot_cnt);
                        Beam_index_get = Orig_Spot_Beam_index(spot_cnt);

                        %判断与基准点迹是否在同一凝聚区

                        tmp1 = abs(Ini_SP.velocity-velocity_get)<=Doppler_th;
                        tmp2 = abs(Ini_SP.range-range_get)<=Range_th;
                        tmp3 = abs(Ini_SP.angle-angle_get)<=Azimuth_th;
                        Judge_SameSP = (tmp1&tmp2&tmp3);
                    
                        if(Judge_SameSP==1)%在同一凝聚区则进行递推求精，否则不做

                           %递推求精
                           velocity_NJ = (Sum_Amp*velocity_NJ+amp_get*velocity_get)/(Sum_Amp+amp_get);
                           range_NJ = (Sum_Amp*range_NJ+amp_get*range_get)/(Sum_Amp+amp_get);
                           %20161111更改，利用信噪比最大的点的测角值作为最终结果
                           if(amp_get>Ini_SP.amp)
                                angle_NJ = angle_get;
%                                 velocity_NJ=velocity_get;%add 20170604
                                amp_NJ=amp_get;
                                Beam_index_NJ=Beam_index_get;
                           else
                                angle_NJ = Ini_SP.angle;
%                                  velocity_NJ=Ini_SP.velocity;%add 20170604
                                amp_NJ=Ini_SP.amp;
                                Beam_index_NJ=Ini_SP.Beam_index;
                           end
                           NJ_cnt=NJ_cnt+1;
                            NJ_array(SP_num_afterNingJu).angle(NJ_cnt)=angle_get;
                            NJ_array(SP_num_afterNingJu).range(NJ_cnt)=range_get;
                            NJ_array(SP_num_afterNingJu).velocity(NJ_cnt)=velocity_get;
                            NJ_array(SP_num_afterNingJu).amp(NJ_cnt)=amp_get;
                            NJ_array(SP_num_afterNingJu).Beam_index(NJ_cnt)=Beam_index_get;
                           %更新Sum_Amp
                           Sum_Amp = Sum_Amp+amp_get;
                           %更新已凝聚点迹数目
                           flag_set_sum = flag_set_sum+1;
                           %重置已经凝聚标志
                           Orig_Spot_flag(spot_cnt) = 1;
                           %20161111添加如下代码
                            Ini_SP.velocity = velocity_NJ;
                            Ini_SP.range = range_NJ;
                            Ini_SP.angle = angle_NJ;
                            Ini_SP.amp = amp_NJ;
                            Ini_SP.Beam_index=Beam_index_NJ;
                            
                        end
                    end
                end
            end
            N(SP_num_afterNingJu)=N_Matrix(Beam_index_NJ,round(range_NJ));

            %做完一次凝聚过程后，重置初始值获得标志为未获得
            Ini_Get = 0;

            %将求精后的参数赋值给输出变量
            velocity_NJ = -(velocity_NJ-MTD_Length/2)*c_speed/fc/PRI/(MTD_Length)/2;
            Tmp_Spot_AfterNingju_velocity(SP_num_afterNingJu) = velocity_NJ;

            %将距离单元号转变为实际的公里数
            doppler_spectrum(SP_num_afterNingJu,:)=squeeze(MTI_result(Beam_index_NJ,:,round(range_NJ)));
    	    range_NJ_km = range_NJ*0.15/Fs;  %  range_NJ/1084*50
            Tmp_Spot_AfterNingju_range(SP_num_afterNingJu) = range_NJ_km;
            Tmp_Spot_AfterNingju_angle(SP_num_afterNingJu) = angle_NJ; 
            Tmp_Spot_AfterNingju_amp(SP_num_afterNingJu) = amp_NJ; 
            Tmp_Spot_AfterNingju_Beam_index(SP_num_afterNingJu) = Beam_index_NJ; 
        end
        
        %% 添加目标剔除程序，删除未和其它目标凝聚的点，或者凝聚点数特别少的堤点
        NJ_thres=1;%这个值需要根据实际情况确认
        good_spot_num=0;
        spot_cnt=1;
        for spot_cnt=1:SP_num_afterNingJu
            NJ_num=size(NJ_array(spot_cnt).angle);
            if(NJ_num(2)>NJ_thres)
                good_spot_num=good_spot_num+1;
                Spot_Out_Struct.range(good_spot_num)=Tmp_Spot_AfterNingju_range(spot_cnt) + RangeStart_Km;
                Spot_Out_Struct.velocity(good_spot_num)=Tmp_Spot_AfterNingju_velocity(spot_cnt);
                Spot_Out_Struct.angle(good_spot_num)=Tmp_Spot_AfterNingju_angle(spot_cnt);
                Spot_Out_Struct.amp(good_spot_num)=10*log10(Tmp_Spot_AfterNingju_amp(spot_cnt)./N(spot_cnt));
                Spot_Out_Struct.Beam_index(good_spot_num)=Tmp_Spot_AfterNingju_Beam_index(spot_cnt);
                doppler_spectrum_good(good_spot_num,:)=doppler_spectrum(spot_cnt,:);
            end
        end
        Spot_Out_Struct.SpotNum=good_spot_num;
        
        
        
        
% % %         MTD_Length
% %         Spot_Out_Struct.SpotNum = SP_num_afterNingJu;  %得到凝聚后的点迹个数￥￥￥￥￥￥￥￥   
% % %         Spot_Out_Struct.range = Tmp_Spot_AfterNingju_range + RangeStart_Km-14.5;  %得到凝聚后的点迹距离￥￥￥￥￥￥￥￥    
% %         Spot_Out_Struct.range = Tmp_Spot_AfterNingju_range + RangeStart_Km;  %得到凝聚后的点迹距离￥￥￥￥￥￥￥￥           
% % 
% %         Spot_Out_Struct.velocity = Tmp_Spot_AfterNingju_velocity;  %得到凝聚后的点迹速度￥￥￥￥￥￥￥￥   
% %         Spot_Out_Struct.angle = Tmp_Spot_AfterNingju_angle;  %得到凝聚后的点迹角度￥￥￥￥￥￥￥￥
% % %         for spot_cnt=1:Spot_Out_Struct.SpotNum
% % %             N(spot_cnt)=N_Matrix(Tmp_Spot_AfterNingju_Beam_index(spot_cnt),round(range_NJ(spot_cnt)));
% % %         end
% % %         Spot_Out_Struct.amp = 10*log10(Tmp_Spot_AfterNingju_amp./N);  %
% %         Spot_Out_Struct.amp = 10*log10(Tmp_Spot_AfterNingju_amp./N);  %
% %         Spot_Out_Struct.Beam_index = Tmp_Spot_AfterNingju_Beam_index; %得到凝聚后的波束编号
        if(good_spot_num>0)
            DP=doppler_spectrum_good;
        else
            Spot_Out_Struct.SpotNum = 0;    %无点迹￥￥￥￥￥￥￥￥
            Spot_Out_Struct.range = Tmp_Spot_AfterNingju_range;  %得到凝聚后的点迹距离￥￥￥￥￥￥￥￥           

            Spot_Out_Struct.velocity = Tmp_Spot_AfterNingju_velocity;  %得到凝聚后的点迹速度￥￥￥￥￥￥￥￥   
            Spot_Out_Struct.angle = Tmp_Spot_AfterNingju_angle;  %得到凝聚后的点迹角度￥￥￥￥￥￥￥￥ 
            Spot_Out_Struct.amp = Tmp_Spot_AfterNingju_amp;  %得到凝聚后的点迹角度￥￥￥￥￥￥￥￥   
            Spot_Out_Struct.Beam_index = Tmp_Spot_AfterNingju_Beam_index; %得到凝聚后的波束编号
            DP=zeros(100,MTD_Length);            
        end
    
    else
        Spot_Out_Struct.SpotNum = 0;    %无点迹￥￥￥￥￥￥￥￥
        Spot_Out_Struct.range = Tmp_Spot_AfterNingju_range;  %得到凝聚后的点迹距离￥￥￥￥￥￥￥￥           

        Spot_Out_Struct.velocity = Tmp_Spot_AfterNingju_velocity;  %得到凝聚后的点迹速度￥￥￥￥￥￥￥￥   
        Spot_Out_Struct.angle = Tmp_Spot_AfterNingju_angle;  %得到凝聚后的点迹角度￥￥￥￥￥￥￥￥ 
        Spot_Out_Struct.amp = Tmp_Spot_AfterNingju_amp;  %得到凝聚后的点迹角度￥￥￥￥￥￥￥￥   
        Spot_Out_Struct.Beam_index = Tmp_Spot_AfterNingju_Beam_index; %得到凝聚后的波束编号
        DP=zeros(100,MTD_Length);
        NJ_array=0;
    end
    
    clear inputBuf
