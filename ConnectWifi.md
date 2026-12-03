This is the step to connect wifi from Raspberry Pi.

1. Connect the Raspberry Pi first before changing to another connection.
2. Paste in the command "sudo nano /etc/netplan/50-cloud-init.yaml"
<img width="606" height="327" alt="image" src="https://github.com/user-attachments/assets/07da9f3c-bdc3-40cf-ba2b-437d40e283a9" />

3. To save the wifi (Ctrl+O, Enter, Ctrl+X)
4. Then apply them "sudo netplan apply"
5. To check the connection "hostname -I" 
#Pi will show connection which Ip Address that are connect.
