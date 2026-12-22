-- The Swift Brewfest Ram comes from the Brewfest boss only: the two ram racing apprentices do not sell it for gold
DELETE FROM `npc_vendor` WHERE `entry` IN (24468, 24510) AND `item` = 33977 AND `ExtendedCost` = 0;
