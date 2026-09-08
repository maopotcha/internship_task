#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Bool.h>
#include <sensor_msgs/JointState.h>

#include <sstream>

#include <math.h>

const static int NUM_AXIS = 4;                               //ショベルの動く軸(swing, boom, arm, bucket)の数
const static int SWING = 0, BOOM = 1, ARM = 2, BUCKET = 3;   //各軸のIDの定義
const static int MODE0 = 0, MODE1 = 1, MODE2 = 2, MODE3 = 3, MODE4 = 4, MODE5 = 5, MODE6 = 6, 
                 MODE7 = 7, MODE8 = 8, MODE9 = 9, MODE10 = 10, MODE11 = 11, MODE12 = 12,
                 MODE13 = 13, MODE14 = 14, MODE15 = 15, MODE16 = 16, MODE17 = 17, MODE18 = 18, //各モードIDの定義
                 MODE19 = 19, MODE20 = 20, MODE21 = 21, MODE22 = 22, MODE23 = 23, MODE24 = 24,
                 MODE25 = 25, MODE26 = 26, MODE27 = 27, MODE28 = 28, MODE29 = 29, MODE30 = 30,
                 MODE31 = 31, MODE32 = 32, MODE33 = 33, MODE34 = 34;
const static double SRES_ERROR = 0.104;     //角度偏差の許容値（ここはビルドしなおさなくて済むよう、rosparamで設定できるのが望ましいが）
const static double swing_speed = 0.04;     //スイングの速度制御（1ステップごとに加算）

int count = 0;
std::vector<double> joint_pos(NUM_AXIS); //各関節の現在角度
std::vector<std_msgs::Float64> joint_cmd(NUM_AXIS); //各関節の目標角度
std::vector<double> joint_vel(NUM_AXIS);
std::vector<std_msgs::Float64> joint_vel_cmd(NUM_AXIS); //各関節の目標角度

std_msgs::Bool enable;


/* subscribe対象のメッセージを受信する度に一度実行される関数 */
void jointStateCallback(const sensor_msgs::JointState::ConstPtr &msg)
{
    //ここにはjoint_stateメッセージを受信した時に行う処理を記述する
    for (int i = 0; i < msg->name.size(); i++)
    {
        if (msg->name[i] == "swing_joint")
        {
            joint_pos[SWING] = msg->position[i];
            joint_vel[SWING] = msg->velocity[i];
        }
        else if (msg->name[i] == "boom_joint")
        {
            joint_pos[BOOM] = msg->position[i];
          //  joint_vel[BOOM] = msg->velocity[i];
        }
        else if (msg->name[i] == "arm_joint")
        {
            joint_pos[ARM] = msg->position[i];
            //joint_vel[ARM] = msg->velocity[i];
        }
        else if (msg->name[i] == "bucket_joint")
        {
            joint_pos[BUCKET] = msg->position[i];
            //joint_vel[BUCKET] = msg->velocity[i];
        }
    }
}

int main(int argc, char **argv)
{
    std::vector<std_msgs::Float64> joint_cmd(NUM_AXIS); //各関節の目標角度
    std::vector<std_msgs::Float64> joint_vel_cmd(NUM_AXIS); //各関節の目標角速度
    std::vector<double> joint_error(NUM_AXIS); //各関節の目標角度と現在角度の差分
    double error_norm = 0.0;
    //double velocity = 0.0;

    ros::init(argc, argv, "sample_node");
    ros::NodeHandle n;

    /* Publisherの宣言 */
    ros::Publisher swing_cmd_pub = n.advertise<std_msgs::Float64>("zx120/swing/cmd", 100);
    ros::Publisher boom_cmd_pub = n.advertise<std_msgs::Float64>("zx120/boom/cmd", 100);
    ros::Publisher arm_cmd_pub = n.advertise<std_msgs::Float64>("zx120/arm/cmd", 100);
    ros::Publisher bucket_cmd_pub = n.advertise<std_msgs::Float64>("zx120/bucket/cmd", 100);
    ros::Publisher swing_vel_cmd_pub = n.advertise<std_msgs::Float64>("zx120/swing/cmd", 100);

    ros::Publisher enable_on_off = n.advertise<std_msgs::Bool>("/zx120/bucket/pid_enable", 100);

    /* Subscriberの宣言 */
    ros::Subscriber joint_state_sub = n.subscribe("zx120/joint_states", 100, jointStateCallback);


    /* While loopが回る周期 [Hz] */
    ros::Rate loop_rate(20);

    
    int mode = MODE0; //最初の状態機械をMODE0とする
    joint_cmd[SWING].data = 0.0;
    joint_cmd[BOOM].data = -1.0;
    joint_cmd[ARM].data = 1.0;
    joint_cmd[BUCKET].data = 0.0;



    while (ros::ok())
    {
        //ROS_INFO("msg=%f", joint_cmd[SWING].data);
        //ROS_INFO("msg=%f", joint_vel_cmd[SWING].data);

        /* 各関節誤差のnorm値を計算する */
        for (int i = 0; i < NUM_AXIS; i++)
        {
            joint_error[i] = joint_cmd[i].data - joint_pos[i];
            error_norm += pow(joint_error[i], 2.0);
            //velocity += pow(joint_vel[i], 2.0);
        }
        error_norm = sqrt(error_norm);

        //fabs(joint_vel_cmd[SWING].data) = 0.5;

        //velocity = sqrt(velocity);
        
        /*if(joint_vel[SWING] > 1.0)
        {
            ;
        }
    */
        switch (mode)
        {
            
        case MODE0: //アームを持ち上げる
            enable.data = true;
            joint_cmd[SWING].data = 0.0;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 0.0;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE1;
                count = 0;
            }
            break;

        case MODE1: //バケットを地面に付ける

            joint_cmd[SWING].data = 0.0;
            joint_cmd[BOOM].data = -0.32;
            joint_cmd[ARM].data = 0.7;
            joint_cmd[BUCKET].data = -0.25;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE2;
                count = 0;
            }
            break;

        case MODE2: //バケットを地面に入れる
           

            joint_cmd[SWING].data = 0.0;
            joint_cmd[BOOM].data = -0.32;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;
            // 状態機械の遷移条件と遷移先の状態機械を記述する 
        
            /*if (error_norm < SRES_ERROR&&velocity <= 1.01)
            {
                mode = MODE3;
            }
            break;*/

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE3;
                count = 0;
            }
            break;

        case MODE3: //持ち上げる
            enable.data = false;
    
        //前からバケットは動かさない
            joint_cmd[SWING].data = 0.0;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.8;

            //ROS_INFO("joint_cmd[SWING]=%f, joint_pos[SWING]=%f", joint_cmd[SWING], joint_pos[SWING]);
            //ROS_INFO("joint_cmd[BOOM]=%f, joint_pos[BOOM]=%f", joint_cmd[BOOM], joint_pos[BOOM]);
            //ROS_INFO("joint_cmd[ARM]=%f, joint_pos[ARM]=%f", joint_cmd[ARM], joint_pos[ARM]);
            //ROS_INFO("joint_cmd[BUCKET]=%f, joint_pos[BUCKET]=%f", joint_cmd[BUCKET], joint_pos[BUCKET]);

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE4;
                count = 0;
            }
            break;

        case MODE4: //回転
        //前からバケットは動かさない
            enable.data = false;
            
            joint_cmd[SWING].data += swing_speed;
            if(joint_cmd[SWING].data > 1.5)
            {
                joint_cmd[SWING].data = 1.5;
            }
          
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.8;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE5;
                count = 0;
            }
            break;

        case MODE5: //捨てる
            enable.data = true;

            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 0;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 30)
            {
               mode = MODE6;
               count = 0;
            }
            break;
                
        //ここにアームをたたむ動作を加える

        case MODE6: //たたむ
         
            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE7;
                count = 0;
            }
            break;


        case MODE7: //回転
         //前からバケットは動かさない
            enable.data = false;

            joint_cmd[SWING].data -= swing_speed;
            if(joint_cmd[SWING].data < -0.25)
            {
                joint_cmd[SWING].data = -0.25;
            }

            //joint_cmd[SWING].data = -0.25;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE8;
                count = 0;
            }
            break;

        case MODE8: //
         //前からバケットは動かさない
            joint_cmd[SWING].data = -0.25;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 1.0;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE9;
                count = 0;
            }
            break;

        case MODE9:  //バケットを地面に付ける
            enable.data = true;

            joint_cmd[SWING].data = -0.25;
            joint_cmd[BOOM].data = -0.32;
            joint_cmd[ARM].data = 0.7;
            joint_cmd[BUCKET].data = -0.25;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE10;
                count = 0;
            }
            break;

        case MODE10: //バケットを地面に入れる
            joint_cmd[SWING].data = -0.25;
            joint_cmd[BOOM].data = -0.32;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;
        
            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE11;
                count = 0;
            }
            break;

        case MODE11: //持ち上げる
        //前からバケットは動かさない
            enable.data = false;

            joint_cmd[SWING].data = -0.25;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE12;
                count = 0;
            }
            break;

        case MODE12: //回転
        //前からバケットは動かさない

            joint_cmd[SWING].data += swing_speed;
            if(joint_cmd[SWING].data > 1.5)
            {
                joint_cmd[SWING].data = 1.5;
            }
        
            //joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE13;
                count = 0;
            }
            break;

        case MODE13: //捨てる
            enable.data = true;

            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 0;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 30)
            {
               mode = MODE14;
               count = 0;
            }
            break;

        /////
        case MODE14: //アームをたたむ
         
            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;
            
             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE15;
                count = 0;
            }
            break;

        case MODE15: //回転
            //前からバケットは動かさない
            enable.data = false;
          
            joint_cmd[SWING].data -= swing_speed;
            if(joint_cmd[SWING].data < -0.5)
            {
                joint_cmd[SWING].data = -0.5;
            }

            //joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE16;
                count = 0;
            }
            break;

        case MODE16: //
         //前からバケットは動かさない

            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 1.0;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE17;
                count = 0;
            }
            break;

        case MODE17:  //バケットを地面に付ける
            enable.data = true;

            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -0.32;
            joint_cmd[ARM].data = 0.7;
            joint_cmd[BUCKET].data = -0.25;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE18;
                count = 0;
            }
            break;

        case MODE18: //バケットを地面に入れる
            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -0.32;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;
            // 状態機械の遷移条件と遷移先の状態機械を記述する 
        
            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE19;
                count = 0;
            }
            break;

        case MODE19: //持ち上げる
        //前からバケットは動かさない
            enable.data = false;

            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE20;
                count = 0;
            }
            break;

        case MODE20: //回転
            //前からバケットは動かさない

            joint_cmd[SWING].data += swing_speed;
            if(joint_cmd[SWING].data > 1.5)
            {
                joint_cmd[SWING].data = 1.5;
            }

            //joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE21;
                count = 0;
            }
            break;

        case MODE21: //捨てる
            enable.data = true;

            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 0;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 30)
            {
               mode = MODE22;
               count = 0;
            }
            break;

        case MODE22: //アームをたたむ
         
            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;
            
             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE23;
                count = 0;
            }
            break;

        case MODE23: //回転
        //前からバケットは動かさない
            enable.data = false;

            joint_cmd[SWING].data -= swing_speed;
            if(joint_cmd[SWING].data < -0.5)
            {
                joint_cmd[SWING].data = -0.5;
            }

            //joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE24;
                count = 0;
            }
            break;

        case MODE24: //
         //前からバケットは動かさない
            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 1.0;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE25;
                count = 0;
            }
            break;


        case MODE25:  //バケットを地面に付ける
            enable.data = true;

            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -0.25;
            joint_cmd[ARM].data = 0.7;
            joint_cmd[BUCKET].data = -0.25;

             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE26;
                count = 0;
            }
            break;

        case MODE26: //バケットを地面に入れる1
            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -0.25;
            joint_cmd[ARM].data = 1.6;
            joint_cmd[BUCKET].data = 1.0;
        
            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE27;
                count = 0;
            }
            break;

        case MODE27: //バケットを地面に入れる2
            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -0.3;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;
        
            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE28;
                count = 0;
            }
            break;

        case MODE28: //持ち上げる
        //前からバケットは動かさない
            enable.data = false;

            joint_cmd[SWING].data = -0.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE29;
                count = 0;
            }
            break;

        case MODE29: //回転
        //前からバケットは動かさない

            joint_cmd[SWING].data += swing_speed;
            if(joint_cmd[SWING].data > 1.5)
            {
                joint_cmd[SWING].data = 1.5;
            }

            //joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.8;
            joint_cmd[BUCKET].data = 1.8;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
                mode = MODE30;
                count = 0;
            }
            break;

        case MODE30: //捨てる
            enable.data = true;

            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = 0;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 30)
            {
               mode = MODE31;
               count = 0;
            }
            break;

        case MODE31: //
         
            joint_cmd[SWING].data = 1.5;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;
            
             if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 15)
            {
                mode = MODE32;
                count = 0;
            }
            break;

        case MODE32: 
        //前からバケットは動かさない
            enable.data = false;

            joint_cmd[SWING].data -= swing_speed;
            if(joint_cmd[SWING].data < 0.75)
            {
                joint_cmd[SWING].data = 0.75;
            }

            //joint_cmd[SWING].data = 0.75;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 2.0;
            joint_cmd[BUCKET].data = 1.0;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 20)
            {
               mode = MODE33;
               count = 0;
            }
            break;

            case MODE33: 
            //前からバケットは動かさない
            joint_cmd[SWING].data = 0.75;
            joint_cmd[BOOM].data = -0.48;
            joint_cmd[ARM].data = 1.55;
            joint_cmd[BUCKET].data = 1.0;

            if(error_norm < SRES_ERROR)
            {
                count += 1;
            }
            else 
            {
                count = 0;
            }

            if(count >= 10)
            {
               mode = MODE34;
               count = 0;
            }
            break;

        case MODE34://終了
            enable.data = true;

            ROS_INFO("Sample motion completes!");
            break;

        default:
            ROS_WARN("mode has undefined value!");
            break;
        }
        
        

        /* 各関節の目標角度をROSメッセージとしてPublishする処理 */
        enable_on_off.publish(enable);
        swing_cmd_pub.publish(joint_cmd[SWING]);
        boom_cmd_pub.publish(joint_cmd[BOOM]);
        arm_cmd_pub.publish(joint_cmd[ARM]);
        bucket_cmd_pub.publish(joint_cmd[BUCKET]);
        //swing_vel_cmd_pub.publish(joint_vel_cmd[SWING]);

        

        /* 表示させたい情報をROS_INFO関数でターミナル上へテキスト出力する */
        ROS_INFO("error_norm=%f, mode=%d", error_norm, mode);
        ROS_INFO("velocity=%f", joint_vel[SWING]);
        ROS_INFO("count=%d", count);
        ROS_INFO("enable=%d", enable.data);


        ros::spinOnce();
        loop_rate.sleep();
        error_norm = 0.0; /* error_normのクリア */
        //++count;
        
    }
    return 0; //プログラム終了
}
