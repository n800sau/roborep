sudo fail2ban-client status sshd
sudo fail2ban-client status lighttpd-scanner
echo jailed
#sudo fail2ban-client banned
echo in sshd:
sudo fail2ban-client get sshd banip
echo in lighttpd:
sudo fail2ban-client get lighttpd-scanner banip
#echo log
#grep 'Ban' /var/log/fail2ban.log
echo ever jailed last 24h
sudo sqlite3 -separator '|' /var/lib/fail2ban/fail2ban.sqlite3 "select case when timeofban <= cast(strftime('%s','now') as integer) and (bantime < 0 or timeofban+bantime > cast(strftime('%s','now') as integer)) then '*' else '' end,ip,jail,datetime(timeofban,'unixepoch','localtime'),case when bantime < 0 then 'permanent' else datetime(timeofban+bantime,'unixepoch','localtime') end,bantime from bips order by timeofban desc" | python3 ip_geo_table.py --prefix-col 0 1 ip jail banned_at banned_until bantime
echo top 20
sudo sqlite3 -separator '|' /var/lib/fail2ban/fail2ban.sqlite3 "
select case when jailed then '*' else '' end, ip, jail, c, last_ban from (
  select ip, jail, count(*) as c, max(timeofban+bantime) as last_expiry,
    max(case when timeofban <= cast(strftime('%s','now') as integer) and (bantime < 0 or timeofban+bantime > cast(strftime('%s','now') as integer)) then 1 else 0 end) as jailed,
    date(max(timeofban),'unixepoch','localtime') as last_ban,
    cast(substr(ip,1,instr(ip,'.')-1) as integer) as o1,
    cast(substr(substr(ip,instr(ip,'.')+1),1,instr(substr(ip,instr(ip,'.')+1),'.')-1) as integer) as o2,
    cast(substr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),1,
      instr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),'.')-1) as integer) as o3,
    cast(substr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),
      instr(substr(substr(ip,instr(ip,'.')+1),instr(substr(ip,instr(ip,'.')+1),'.')+1),'.')+1) as integer) as o4
  from bips group by ip
) order by c desc, last_ban desc, o1, o2, o3, o4 limit 20" | python3 ip_geo_table.py --prefix-col 0 1 ip jail count last_ban
echo nft
if sudo nft list table inet f2b-table >/dev/null 2>&1; then
  sudo nft list table inet f2b-table | awk '
    /^[[:space:]]*set[[:space:]]+addr-set-/ { inf=1 }
    inf && /^[[:space:]]*}/ { print; inf=0; next }
    inf { print }'
else
  echo "no restriction"
fi
