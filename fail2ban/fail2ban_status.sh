sudo fail2ban-client status sshd
sudo fail2ban-client status lighttpd-scanner
echo banned
sudo fail2ban-client banned
sudo fail2ban-client get sshd banip
sudo fail2ban-client get lighttpd-scanner banip
echo log
#grep 'Ban' /var/log/fail2ban.log
echo all with jail
sudo sqlite3 -separator '|' /var/lib/fail2ban/fail2ban.sqlite3 "select ip,jail,datetime(timeofban,'unixepoch','localtime'),datetime(timeofban+bantime,'unixepoch','localtime'),bantime from bips order by timeofban desc" | python3 ip_geo_table.py 0 ip jail banned_at banned_until bantime
echo top 20
sudo sqlite3 -separator '|' /var/lib/fail2ban/fail2ban.sqlite3 "
select ip, jail, c, last_ban from (
  select ip, jail, count(*) as c,
    date(max(timeofban),'unixepoch','localtime') as last_ban,
    cast(substr(ip,1,instr(ip,'.')-1) as integer) as o1,
    cast(substr(substr(ip,instr(ip,'.')+1),1,instr(substr(ip,instr(ip,'.')+1),'.')-1) as integer) as o2,
    cast(substr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),1,
      instr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),'.')-1) as integer) as o3,
    cast(substr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),
      instr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),'.')+1) as integer) as o4
  from bips group by ip
) order by c desc, last_ban desc, o1, o2, o3, o4 limit 20" | python3 ip_geo_table.py 0 ip jail count last_ban
echo nft
if sudo nft list table inet f2b-table >/dev/null 2>&1; then
  sudo nft list table inet f2b-table
else
  echo "no restriction"
fi
